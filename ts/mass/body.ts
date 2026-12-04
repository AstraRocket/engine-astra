// OpenRocket's body components: SymmetricComponent (the 128-division volume and CG integration), Transition and
// its shapes, NoseCone and BodyTube (rocketcomponent/*.java). Aerodynamic and inertia figures are left out; every
// cache and automatic-radius side effect the mass model can observe is kept.
import {
  AERODYNAMIC_CHANGE,
  BOTH_CHANGE,
  ComponentAssembly,
  defaultName,
  ExternalComponent,
  MASS_CHANGE,
  MOTOR_CHANGE,
  type MotorConfig,
  type MotorMount,
  type RadialParent,
  type RocketComponent,
} from './component';
import { Coord, EPSILON, clamp, equals, hypot, mmax, must, pow2, pow3, safeSqrt } from './math';

export const DEFAULT_RADIUS = 0.025;
export const DEFAULT_THICKNESS = 0.002;
/** SymmetricComponent.DIVISIONS: slices in the volume integration. */
const DIVISIONS = 128;

/** BodyComponent and SymmetricComponent: a rotationally symmetric outer body part placed AFTER its predecessor. */
export abstract class SymmetricComponent extends ExternalComponent implements RadialParent {
  protected filled = false;
  protected thickness = DEFAULT_THICKNESS;
  protected volume = Number.NaN;
  protected cg: Coord | null = null;
  protected longitudinalUnitInertia = Number.NaN;
  protected rotationalUnitInertia = Number.NaN;
  private fullVolume = Number.NaN;
  private wetArea = Number.NaN;
  private planArea = Number.NaN;
  private planCenter = Number.NaN;

  constructor() {
    super('after');
  }

  abstract getRadiusAt(x: number): number;
  abstract getInnerRadiusAt(x: number): number;
  abstract getForeRadius(): number;
  abstract isForeRadiusAutomatic(): boolean;
  abstract getAftRadius(): number;
  abstract isAftRadiusAutomatic(): boolean;
  protected abstract getFrontAutoRadius(): number;
  protected abstract getRearAutoRadius(): number;
  abstract usesPreviousCompAutomatic(): boolean;
  abstract usesNextCompAutomatic(): boolean;

  override isBodyComponent(): boolean {
    return true;
  }

  /** BodyComponent.setLength. */
  setLength(length: number): void {
    if (this.length === length) return;
    this.length = Math.max(length, 0);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getMaxRadius(): number {
    return mmax(this.getForeRadius(), this.getAftRadius());
  }

  getThickness(): number {
    if (this.filled) return Math.max(this.getForeRadius(), this.getAftRadius());
    return this.thickness;
  }

  setThickness(thickness: number, doClamping = true): void {
    if (this.thickness === thickness && !this.filled) return;
    this.thickness = doClamping ? clamp(thickness, 0, this.getMaxRadius()) : thickness;
    this.filled = false;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  isFilled(): boolean {
    return this.filled;
  }

  setFilled(filled: boolean): void {
    if (this.filled === filled) return;
    this.filled = filled;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  override isAfter(): boolean {
    return true;
  }

  getComponentVolume(): number {
    if (Number.isNaN(this.volume)) this.calculateProperties();
    return this.volume;
  }

  getComponentCG(): Coord {
    if (this.cg === null) this.calculateProperties();
    return must(this.cg, 'CG after calculateProperties');
  }

  /** getFullVolume: the volume as if filled, which the slender-body CP reads. */
  getFullVolume(): number {
    if (Number.isNaN(this.fullVolume)) this.calculateProperties();
    return this.fullVolume;
  }

  /** getComponentWetArea: the outer surface, for skin friction. */
  getComponentWetArea(): number {
    if (Number.isNaN(this.wetArea)) this.calculateProperties();
    return this.wetArea;
  }

  /** getComponentPlanformArea: the side silhouette's area. */
  getComponentPlanformArea(): number {
    if (Number.isNaN(this.planArea)) this.calculateProperties();
    return this.planArea;
  }

  /** getComponentPlanformCenter: the silhouette's centroid along the axis, where body lift acts. */
  getComponentPlanformCenter(): number {
    if (Number.isNaN(this.planCenter)) this.calculateProperties();
    return this.planCenter;
  }

  private static calculateCG(l: number, r1: number, r2: number): Coord {
    const volume = l * (pow2(r1) + r1 * r2 + pow2(r2));
    let cg: number;
    if (volume < EPSILON) {
      cg = l / 2.0;
    } else {
      cg = (l * (pow2(r1) + 2.0 * r1 * r2 + 3 * pow2(r2))) / (4.0 * (pow2(r1) + r1 * r2 + pow2(r2)));
    }
    return new Coord(cg, 0, 0, volume);
  }

  getLongitudinalUnitInertia(): number {
    if (Number.isNaN(this.longitudinalUnitInertia)) this.calculateProperties();
    return this.longitudinalUnitInertia;
  }

  getRotationalUnitInertia(): number {
    if (Number.isNaN(this.rotationalUnitInertia)) this.calculateProperties();
    return this.rotationalUnitInertia;
  }

  /** The x extent of getInstanceBoundingBox: the length, after reading both end radii. */
  override instanceBoxX(): readonly [number, number] {
    const length = this.getLength();
    Math.max(this.getForeRadius(), this.getAftRadius());
    return [Math.min(0, length), Math.max(0, length)];
  }

  private static calculateUnitRotMOI(r1: number, r2: number): number {
    if (Math.abs(r1 - r2) < EPSILON) return (10.0 * pow2(r1)) / 6.0;
    return (Math.pow(r2, 5) - Math.pow(r1, 5)) / (Math.pow(r2, 3) - Math.pow(r1, 3));
  }

  private static calculateLongMOICone(h: number, r: number): number {
    const m = pow2(r) * h;
    return 3 * m * (pow2(r) / 20.0 + pow2(h) / 5.0);
  }

  /** A frustum's longitudinal inertia about its own CG: the difference of two cones sharing a tip. */
  private static calculateLongMOI(l: number, r1: number, r2: number, cg: Coord): number {
    if (Math.abs(r1 - r2) < EPSILON) return (cg.w * (3 * pow2(r1) + pow2(l))) / 12.0;
    let shiftCG = cg.x;
    if (r1 > r2) {
      const tmp = r1;
      r1 = r2;
      r2 = tmp;
      shiftCG = l - cg.x;
    }
    const h2 = (l * r2) / (r2 - r1);
    const h1 = (h2 * r1) / r2;
    const moi1 = SymmetricComponent.calculateLongMOICone(h1, r1);
    const moi2 = SymmetricComponent.calculateLongMOICone(h2, r2);
    let moi = moi2 - moi1;
    moi = moi - pow2(h1 + shiftCG) * cg.w;
    return moi;
  }

  /** SymmetricComponent.calculateProperties: volume, CG, unit inertias, and the full volume and planform. */
  protected calculateProperties(): void {
    this.wetArea = 0;
    this.planArea = 0;
    this.planCenter = 0;
    this.fullVolume = 0;
    this.volume = 0;
    this.longitudinalUnitInertia = 0;
    this.rotationalUnitInertia = 0;
    this.cg = new Coord();
    let cgx = 0;
    if (this.getLength() < EPSILON) return;
    for (let n = 0; n < DIVISIONS; n++) {
      const x1 = (n * this.getLength()) / DIVISIONS;
      const x2 = ((n + 1) * this.getLength()) / DIVISIONS;
      const l = x2 - x1;
      const r1o = this.getRadiusAt(x1);
      const r2o = this.getRadiusAt(x2);
      const hyp = hypot(r2o - r1o, l);
      const height = (this.thickness * hyp) / l;
      let r1i: number;
      let r2i: number;
      if (this.filled) {
        r1i = 0;
        r2i = 0;
      } else {
        r1i = mmax(r1o - height, 0);
        r2i = mmax(r2o - height, 0);
      }
      const fullCG = SymmetricComponent.calculateCG(l, r1o, r2o);
      const innerCG = SymmetricComponent.calculateCG(l, r1i, r2i);
      const dV = fullCG.w - innerCG.w;
      const dCG = dV === 0.0 ? l / 2.0 : (fullCG.x * fullCG.w - innerCG.x * innerCG.w) / dV;
      const dCGx = dV * (x1 + dCG);
      const ixxOuter = SymmetricComponent.calculateUnitRotMOI(r1o, r2o);
      const ixxInner = SymmetricComponent.calculateUnitRotMOI(r1i, r2i);
      const Ixx = ixxOuter * fullCG.w - ixxInner * innerCG.w;
      let Iyy =
        SymmetricComponent.calculateLongMOI(l, r1o, r2o, fullCG) -
        SymmetricComponent.calculateLongMOI(l, r1i, r2i, innerCG);
      Iyy += dV * pow2(x1 + dCG);
      this.volume += dV;
      this.fullVolume += fullCG.w;
      cgx += dCGx;
      this.rotationalUnitInertia += Ixx;
      this.longitudinalUnitInertia += Iyy;
      this.wetArea += (r1o + r2o) * Math.sqrt(pow2(r1o - r2o) + pow2(l));
      const dA = l * (r1o + r2o);
      this.planArea += dA;
      const planMoment = dA * x1 + 2.0 * pow2(l) * (r1o / 6.0 + r2o / 3.0);
      this.planCenter += planMoment;
    }
    if (this.planArea > 0) this.planCenter /= this.planArea;
    this.rotationalUnitInertia /= this.volume;
    this.longitudinalUnitInertia /= this.volume;
    this.volume *= Math.PI / 3.0;
    this.fullVolume *= Math.PI / 3.0;
    this.wetArea *= Math.PI;
    cgx *= Math.PI / 3.0;
    this.rotationalUnitInertia *= 3.0 / 10.0;
    if (this.volume < 0.0000000001) {
      this.volume = 0;
      this.cg = new Coord(this.getLength() / 2, 0, 0, 0);
    } else {
      this.cg = new Coord(cgx / this.volume, 0, 0, this.getMaterial().density * this.volume);
    }
    if (equals(this.volume, 0)) {
      this.rotationalUnitInertia = 0;
      this.longitudinalUnitInertia = 0;
      return;
    }
    // Shifted to the CG.
    this.longitudinalUnitInertia = this.longitudinalUnitInertia - pow2(this.cg.x);
  }

  override componentChanged(type: number): void {
    super.componentChanged(type);
    if ((type & (AERODYNAMIC_CHANGE | MASS_CHANGE)) !== 0) {
      this.wetArea = Number.NaN;
      this.planArea = Number.NaN;
      this.planCenter = Number.NaN;
      this.fullVolume = Number.NaN;
      this.volume = Number.NaN;
      this.cg = null;
      this.longitudinalUnitInertia = Number.NaN;
      this.rotationalUnitInertia = Number.NaN;
    }
  }

  /**
   * getPreviousSymmetricComponent: the nearest in-line body part before this one, looking back through earlier
   * stages (or earlier children of the tube carrying this part's pod), then into any pod hanging off it.
   */
  getPreviousSymmetricComponent(): SymmetricComponent | null {
    if (this.parent === null || this.parent.parent === null) return null;
    const grandParent = this.parent.parent;
    let searchParentIndex = grandParent.children.indexOf(this.parent);
    let searchSiblingIndex = this.parent.children.indexOf(this) - 1;
    while (0 <= searchParentIndex) {
      const searchParent = grandParent.children[searchParentIndex]!;
      if (searchParent instanceof ComponentAssembly) {
        while (0 <= searchSiblingIndex) {
          const sibling = searchParent.children[searchSiblingIndex]!;
          if (sibling instanceof SymmetricComponent && this.inline(sibling)) {
            return SymmetricComponent.fromAssemblyBefore(sibling, sibling, 0);
          }
          --searchSiblingIndex;
        }
      }
      --searchParentIndex;
      if (0 <= searchParentIndex) searchSiblingIndex = grandParent.children[searchParentIndex]!.children.length - 1;
    }
    // This part may sit in an assembly in line with the body part that carries it.
    if (grandParent instanceof SymmetricComponent && this.inline(grandParent)) {
      if (this.parent.getAxialOffsetAs('top') + this.getAxialOffsetAs('top') > 0) return grandParent;
      return grandParent.getPreviousSymmetricComponent();
    }
    return null;
  }

  /** getPreviousSymmetricComponentFromComponentAssembly: a wider in-line pod flush with the candidate's end wins. */
  private static fromAssemblyBefore(
    parent: SymmetricComponent | null,
    previous: SymmetricComponent | null,
    flushOffset: number,
  ): SymmetricComponent | null {
    if (previous === null) return parent;
    if (parent === null) return previous;
    let maxRadius = previous.isAftRadiusAutomatic() ? 0 : previous.getAftRadius();
    let previousComponent: SymmetricComponent | null = previous;
    for (const assembly of parent.children) {
      if (!(assembly instanceof ComponentAssembly) || assembly.children.length === 0) continue;
      const lastChild = assembly.children[assembly.children.length - 1]!;
      if (!(lastChild instanceof SymmetricComponent && parent.inline(lastChild))) continue;
      const flushDeviation = flushOffset + assembly.getAxialOffsetAs('bottom');
      if (equals(flushDeviation, 0) && !lastChild.isAftRadiusAutomatic() && lastChild.getAftRadius() > maxRadius) {
        previousComponent = lastChild;
        maxRadius = previousComponent.getAftRadius();
      }
      previousComponent = SymmetricComponent.fromAssemblyBefore(lastChild, previousComponent, flushDeviation);
      if (previousComponent !== null && !previousComponent.isAftRadiusAutomatic()) {
        maxRadius = previousComponent.getAftRadius();
      }
    }
    return previousComponent;
  }

  getNextSymmetricComponent(): SymmetricComponent | null {
    if (this.parent === null || this.parent.parent === null) return null;
    const grandParent = this.parent.parent;
    let searchParentIndex = grandParent.children.indexOf(this.parent);
    let searchSiblingIndex = this.parent.children.indexOf(this) + 1;
    while (searchParentIndex < grandParent.children.length) {
      const searchParent = grandParent.children[searchParentIndex]!;
      if (searchParent instanceof ComponentAssembly) {
        while (searchSiblingIndex < searchParent.children.length) {
          const sibling = searchParent.children[searchSiblingIndex]!;
          if (sibling instanceof SymmetricComponent && this.inline(sibling)) {
            return SymmetricComponent.fromAssemblyAfter(sibling, sibling, 0);
          }
          ++searchSiblingIndex;
        }
      }
      ++searchParentIndex;
      searchSiblingIndex = 0;
    }
    // A pod hanging off this part may be in line with it.
    for (const child of this.children) {
      if (!(child instanceof ComponentAssembly)) continue;
      for (const grandchild of child.children) {
        if (grandchild instanceof SymmetricComponent && this.inline(grandchild)) {
          if (this.parent.getAxialOffsetAs('bottom') + this.getAxialOffsetAs('bottom') < 0) return grandchild;
          return grandchild.getNextSymmetricComponent();
        }
      }
    }
    return null;
  }

  /** getNextSymmetricComponentFromComponentAssembly: a wider in-line pod flush with the candidate's front wins. */
  private static fromAssemblyAfter(
    parent: SymmetricComponent | null,
    next: SymmetricComponent | null,
    flushOffset: number,
  ): SymmetricComponent | null {
    if (next === null) return parent;
    if (parent === null) return next;
    let maxRadius = next.isForeRadiusAutomatic() ? 0 : next.getForeRadius();
    let nextComponent: SymmetricComponent | null = next;
    for (const assembly of parent.children) {
      if (!(assembly instanceof ComponentAssembly) || assembly.children.length === 0) continue;
      const firstChild = assembly.children[0]!;
      if (!(firstChild instanceof SymmetricComponent && parent.inline(firstChild))) continue;
      const flushDeviation = flushOffset + assembly.getAxialOffsetAs('top');
      if (equals(flushDeviation, 0) && !firstChild.isForeRadiusAutomatic() && firstChild.getForeRadius() > maxRadius) {
        nextComponent = firstChild;
        maxRadius = nextComponent.getForeRadius();
      }
      nextComponent = SymmetricComponent.fromAssemblyAfter(firstChild, nextComponent, flushDeviation);
      if (nextComponent !== null && !nextComponent.isForeRadiusAutomatic()) {
        maxRadius = nextComponent.getForeRadius();
      }
    }
    return nextComponent;
  }

  /**
   * SymmetricComponent.inline: siblings are in line; otherwise each side's pod or booster set must sit on the axis.
   * A candidate in a pod hanging off this automatic-radius part is refused, which keeps the radius search finite.
   */
  private inline(candidate: RocketComponent): boolean {
    if (this.parent === candidate.parent) return true;
    const own = this.parent?.ringRadiusFor(this) ?? null;
    if (own !== null && !equals(own, 0)) return false;
    const candidateParent = candidate.parent;
    if (candidateParent !== null && candidateParent.isRingAssembly()) {
      if (candidateParent.parent === this && (this.isAftRadiusAutomatic() || this.isForeRadiusAutomatic())) {
        return false;
      }
      return equals(must(candidateParent.ringRadiusFor(candidate), 'ring radius'), 0);
    }
    return true;
  }

  /** Exposed for neighbors: the radius this part offers the part behind it, or -1 when it has none to give. */
  frontAutoRadius(): number {
    return this.getFrontAutoRadius();
  }

  rearAutoRadius(): number {
    return this.getRearAutoRadius();
  }
}

export interface Shape {
  readonly key: 'conical' | 'ogive' | 'ellipsoid' | 'power' | 'parabolic' | 'haack';
  readonly canClip: boolean;
  defaultParameter(): number;
  minParameter(): number;
  maxParameter(): number;
  getRadius(x: number, radius: number, length: number, param: number): number;
}

/** Transition.MINFEATURE. */
const MINFEATURE = 0.001;
const CLIP_PRECISION = 0.0001;

const CONICAL: Shape = {
  key: 'conical',
  canClip: false,
  defaultParameter: () => 0,
  minParameter: () => 0,
  maxParameter: () => 1,
  getRadius: (x, radius, length) => (radius * x) / length,
};

export const SHAPES: Record<Shape['key'], Shape> = {
  conical: CONICAL,
  ogive: {
    key: 'ogive',
    canClip: false,
    defaultParameter: () => 1.0,
    minParameter: () => 0,
    maxParameter: () => 1,
    getRadius(x, radius, length, param) {
      if (length < radius) {
        x = (x * radius) / length;
        length = radius;
      }
      if (param < MINFEATURE) return CONICAL.getRadius(x, radius, length, param);
      const R = safeSqrt(
        ((pow2(length) + pow2(radius)) * (pow2((2 - param) * length) + pow2(param * radius))) /
          (4 * pow2(param * radius)),
      );
      const L = length / param;
      const y0 = safeSqrt(R * R - L * L);
      return safeSqrt(R * R - (L - x) * (L - x)) - y0;
    },
  },
  ellipsoid: {
    key: 'ellipsoid',
    canClip: true,
    defaultParameter: () => 0,
    minParameter: () => 0,
    maxParameter: () => 1,
    getRadius(x, radius, length) {
      x = (x * radius) / length;
      return safeSqrt(2 * radius * x - x * x);
    },
  },
  power: {
    key: 'power',
    canClip: true,
    defaultParameter: () => 0.5,
    minParameter: () => 0,
    maxParameter: () => 1,
    getRadius(x, radius, length, param) {
      if (param <= 0.00001) {
        if (x <= 0.00001) return 0;
        return radius;
      }
      return radius * Math.pow(x / length, param);
    },
  },
  parabolic: {
    key: 'parabolic',
    canClip: false,
    defaultParameter: () => 1.0,
    minParameter: () => 0,
    maxParameter: () => 1,
    // In the Java source's order, radius * (a / (2 - param)); the TeaVM JavaScript build (or-js) evaluates
    // (radius * a) / (2 - param) and can differ by rounding.
    getRadius: (x, radius, length, param) => radius * (((2 * x) / length - param * pow2(x / length)) / (2 - param)),
  },
  haack: {
    key: 'haack',
    canClip: true,
    defaultParameter: () => 0,
    minParameter: () => 0,
    maxParameter: () => 1.0 / 3.0,
    getRadius(x, radius, length, param) {
      const theta = Math.acos(1 - (2 * x) / length);
      if (equals(param, 0)) return radius * safeSqrt((theta - Math.sin(2 * theta) / 2) / Math.PI);
      return radius * safeSqrt((theta - Math.sin(2 * theta) / 2 + param * pow3(Math.sin(theta))) / Math.PI);
    },
  },
};

/** ringCG / ringVolume / ringMass (RocketComponent). */
export function ringMass(outerRadius: number, innerRadius: number, length: number, density: number): number {
  return Math.PI * Math.max(pow2(outerRadius) - pow2(innerRadius), 0) * length * density;
}

export const ringVolume = (outerRadius: number, innerRadius: number, length: number): number =>
  ringMass(outerRadius, innerRadius, length, 1.0);

/** RocketComponent.ringLongitudinalUnitInertia: about a transverse axis through the ring's CG. */
export const ringLongitudinalUnitInertia = (outerRadius: number, innerRadius: number, length: number): number =>
  (3 * (pow2(innerRadius) + pow2(outerRadius)) + pow2(length)) / 12;

/** RocketComponent.ringRotationalUnitInertia. */
export const ringRotationalUnitInertia = (outerRadius: number, innerRadius: number): number =>
  (pow2(innerRadius) + pow2(outerRadius)) / 2;

export const ringCG = (outerRadius: number, innerRadius: number, x1: number, x2: number, density: number): Coord =>
  new Coord((x1 + x2) / 2, 0, 0, ringMass(outerRadius, innerRadius, x2 - x1, density));

export class Transition extends SymmetricComponent {
  private type: Shape = CONICAL;
  private shapeParameter = 0;
  private clipped = true;
  protected foreRadius = DEFAULT_RADIUS;
  protected aftRadius = DEFAULT_RADIUS;
  protected autoForeRadius = true;
  protected autoAftRadius = true;
  private foreShoulderRadius = 0;
  private foreShoulderThickness = 0;
  private foreShoulderLength = 0;
  private foreShoulderCapped = false;
  private aftShoulderRadius = 0;
  private aftShoulderThickness = 0;
  private aftShoulderLength = 0;
  private aftShoulderCapped = false;
  private clipLength = -1;

  constructor() {
    super();
    this.length = DEFAULT_RADIUS * 3;
  }

  getComponentName(): string {
    return defaultName('Transition.Transition');
  }

  /** Internal parts, and of the fin shapes only a freeform one. */
  isCompatible(c: RocketComponent): boolean {
    return c.isInternalComponent() || c.isFreeformFinSet();
  }

  override setLength(length: number): void {
    if (this.length === length) return;
    super.setLength(length);
  }

  // ---- radii ----

  getForeRadius(): number {
    if (this.isForeRadiusAutomatic()) this.foreRadius = this.getAutoForeRadius();
    return this.foreRadius;
  }

  protected getAutoForeRadius(): number {
    const c = this.getPreviousSymmetricComponent();
    return c !== null ? c.frontAutoRadius() : DEFAULT_RADIUS;
  }

  setForeRadius(radius: number, doClamping = true): void {
    if (this.foreRadius === radius && this.autoForeRadius === false) return;
    this.autoForeRadius = false;
    this.foreRadius = Math.max(radius, 0);
    if (doClamping && this.thickness > this.foreRadius && this.thickness > this.aftRadius)
      this.thickness = Math.max(this.foreRadius, this.aftRadius);
    this.fireComponentChangeEvent(BOTH_CHANGE);
    this.setForeShoulderRadius(this.getForeShoulderRadius(), doClamping);
  }

  isForeRadiusAutomatic(): boolean {
    return this.autoForeRadius;
  }

  setForeRadiusAutomatic(auto: boolean, sanityCheck = false): void {
    if (sanityCheck) auto = auto && this.canUsePreviousCompAutomatic();
    if (this.autoForeRadius === auto) return;
    this.autoForeRadius = auto;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  protected getAutoForeThickness(): number {
    const c = this.getPreviousSymmetricComponent();
    return c !== null ? c.getThickness() : this.getThickness();
  }

  getAftRadius(): number {
    if (this.isAftRadiusAutomatic()) this.aftRadius = this.getAutoAftRadius();
    return this.aftRadius;
  }

  protected getAutoAftRadius(): number {
    const c = this.getNextSymmetricComponent();
    return c !== null ? c.rearAutoRadius() : DEFAULT_RADIUS;
  }

  setAftRadius(radius: number, doClamping = true): void {
    if (this.aftRadius === radius && this.autoAftRadius === false) return;
    this.autoAftRadius = false;
    this.aftRadius = Math.max(radius, 0);
    if (doClamping && this.thickness > this.foreRadius && this.thickness > this.aftRadius)
      this.thickness = Math.max(this.foreRadius, this.aftRadius);
    this.fireComponentChangeEvent(BOTH_CHANGE);
    this.setAftShoulderRadius(this.getAftShoulderRadius());
  }

  isAftRadiusAutomatic(): boolean {
    return this.autoAftRadius;
  }

  setAftRadiusAutomatic(auto: boolean, sanityCheck = false): void {
    if (sanityCheck) auto = auto && this.canUseNextCompAutomatic();
    if (this.autoAftRadius === auto) return;
    this.autoAftRadius = auto;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  protected getAutoAftThickness(): number {
    const c = this.getNextSymmetricComponent();
    return c !== null ? c.getThickness() : this.getThickness();
  }

  protected getFrontAutoRadius(): number {
    if (this.isAftRadiusAutomatic()) return -1;
    return this.getAftRadius();
  }

  protected getRearAutoRadius(): number {
    if (this.isForeRadiusAutomatic()) return -1;
    return this.getForeRadius();
  }

  usesPreviousCompAutomatic(): boolean {
    return this.isForeRadiusAutomatic();
  }

  usesNextCompAutomatic(): boolean {
    return this.isAftRadiusAutomatic();
  }

  canUsePreviousCompAutomatic(): boolean {
    const ref = this.getPreviousSymmetricComponent();
    if (ref === null) return false;
    return !ref.usesNextCompAutomatic();
  }

  canUseNextCompAutomatic(): boolean {
    const ref = this.getNextSymmetricComponent();
    if (ref === null) return false;
    return !ref.usesPreviousCompAutomatic();
  }

  // ---- shape ----

  getShapeType(): Shape {
    return this.type;
  }

  getShapeParameter(): number {
    return this.shapeParameter;
  }

  setShapeType(type: Shape): void {
    if (this.type === type) return;
    this.type = type;
    this.clipped = type.canClip;
    this.shapeParameter = type.defaultParameter();
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setShapeParameter(n: number): void {
    if (this.shapeParameter === n) return;
    this.shapeParameter = clamp(n, this.type.minParameter(), this.type.maxParameter());
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  isClipped(): boolean {
    if (!this.type.canClip) return false;
    return this.clipped;
  }

  setClipped(c: boolean): void {
    if (this.clipped === c) return;
    this.clipped = c;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  // ---- shoulders ----

  getForeShoulderRadius(): number {
    return this.foreShoulderRadius;
  }

  setForeShoulderRadius(foreShoulderRadius: number, doClamping = true): void {
    if (doClamping) foreShoulderRadius = Math.min(foreShoulderRadius, this.getForeRadius());
    if (equals(this.foreShoulderRadius, foreShoulderRadius)) return;
    this.foreShoulderRadius = foreShoulderRadius;
    if (doClamping) this.foreShoulderThickness = Math.min(this.foreShoulderRadius, this.foreShoulderThickness);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getForeShoulderThickness(): number {
    return this.foreShoulderThickness;
  }

  setForeShoulderThickness(t: number): void {
    if (equals(this.foreShoulderThickness, t)) return;
    this.foreShoulderThickness = t;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getForeShoulderLength(): number {
    return this.foreShoulderLength;
  }

  /** A shoulder grown from zero is seeded with the neighbor's radius and wall. */
  setForeShoulderLength(foreShoulderLength: number): void {
    if (equals(this.foreShoulderLength, foreShoulderLength)) return;
    if (equals(foreShoulderLength, 0)) {
      this.foreShoulderLength = 0;
      this.setForeShoulderRadius(0);
      this.setForeShoulderThickness(0);
      this.setForeShoulderCapped(false);
    } else if (equals(this.getForeShoulderLength(), 0)) {
      const wallThickness = this.getAutoForeThickness();
      const radius = this.getAutoForeRadius();
      this.foreShoulderLength = foreShoulderLength;
      if (equals(this.getForeShoulderRadius(), 0)) this.setForeShoulderRadius(radius - wallThickness);
      if (equals(this.getForeShoulderThickness(), 0)) this.setForeShoulderThickness(wallThickness);
      this.setForeShoulderCapped(true);
    } else {
      this.foreShoulderLength = foreShoulderLength;
    }
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  isForeShoulderCapped(): boolean {
    return this.foreShoulderCapped;
  }

  setForeShoulderCapped(capped: boolean): void {
    if (this.foreShoulderCapped === capped) return;
    this.foreShoulderCapped = capped;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getAftShoulderRadius(): number {
    return this.aftShoulderRadius;
  }

  setAftShoulderRadius(aftShoulderRadius: number, doClamping = true): void {
    if (doClamping) aftShoulderRadius = Math.min(aftShoulderRadius, this.getAftRadius());
    if (equals(this.aftShoulderRadius, aftShoulderRadius)) return;
    this.aftShoulderRadius = aftShoulderRadius;
    if (doClamping) this.aftShoulderThickness = Math.min(this.aftShoulderRadius, this.aftShoulderThickness);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getAftShoulderThickness(): number {
    return this.aftShoulderThickness;
  }

  setAftShoulderThickness(t: number): void {
    if (equals(this.aftShoulderThickness, t)) return;
    this.aftShoulderThickness = t;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getAftShoulderLength(): number {
    return this.aftShoulderLength;
  }

  setAftShoulderLength(aftShoulderLength: number): void {
    if (equals(this.aftShoulderLength, aftShoulderLength)) return;
    if (equals(aftShoulderLength, 0)) {
      this.aftShoulderLength = 0;
      this.setAftShoulderRadius(0);
      this.setAftShoulderThickness(0);
      this.setAftShoulderCapped(false);
    } else if (equals(this.getAftShoulderLength(), 0)) {
      const wallThickness = this.getAutoAftThickness();
      const radius = this.getAutoAftRadius();
      this.aftShoulderLength = aftShoulderLength;
      if (equals(this.getAftShoulderRadius(), 0)) this.setAftShoulderRadius(radius - wallThickness);
      if (equals(this.getAftShoulderThickness(), 0)) this.setAftShoulderThickness(wallThickness);
      this.setAftShoulderCapped(true);
    } else {
      this.aftShoulderLength = aftShoulderLength;
    }
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  isAftShoulderCapped(): boolean {
    return this.aftShoulderCapped;
  }

  setAftShoulderCapped(capped: boolean): void {
    if (this.aftShoulderCapped === capped) return;
    this.aftShoulderCapped = capped;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  // ---- profile ----

  getRadiusAt(x: number): number {
    if (x < 0) return this.getForeRadius();
    if (x >= this.length) return this.getAftRadius();
    let r1 = this.getForeRadius();
    let r2 = this.getAftRadius();
    if (r1 === r2) return r1;
    if (r1 > r2) {
      x = this.length - x;
      const tmp = r1;
      r1 = r2;
      r2 = tmp;
    }
    if (this.isClipped()) {
      if (this.clipLength < 0) this.calculateClip(r1, r2);
      return this.type.getRadius(this.clipLength + x, r2, this.clipLength + this.length, this.shapeParameter);
    }
    return r1 + this.type.getRadius(x, r2 - r1, this.length, this.shapeParameter);
  }

  private calculateClip(r1: number, r2: number): void {
    let min = 0;
    let max = this.length;
    if (r1 >= r2) {
      const tmp = r1;
      r1 = r2;
      r2 = tmp;
    }
    if (r1 === 0 || this.length <= 0) {
      this.clipLength = 0;
      return;
    }
    let n = 0;
    while (this.type.getRadius(max, r2, max + this.length, this.shapeParameter) - r1 < 0) {
      min = max;
      max *= 2;
      n++;
      if (n > 10) break;
    }
    for (;;) {
      this.clipLength = (min + max) / 2;
      if (max - min < CLIP_PRECISION) return;
      const val = this.type.getRadius(this.clipLength, r2, this.clipLength + this.length, this.shapeParameter);
      if (val - r1 > 0) max = this.clipLength;
      else min = this.clipLength;
    }
  }

  getInnerRadiusAt(x: number): number {
    return Math.max(this.getRadiusAt(x) - this.thickness, 0);
  }

  /** Transition.calculateProperties: the body, then shoulders and caps, combined by mass. */
  protected override calculateProperties(): void {
    super.calculateProperties();
    if (!(this.getForeShoulderLength() > MINFEATURE || this.getAftShoulderLength() > MINFEATURE)) return;
    const density = this.getMaterial().density;
    const transVolume = this.volume;
    let transLongMOI = this.longitudinalUnitInertia * transVolume;
    const transRotMOI = this.rotationalUnitInertia * transVolume;
    const transCG = must(this.cg, 'transition CG');

    let foreCapVolume = 0.0;
    let foreCapCG = Coord.ZERO;
    let foreCapLongMOI = 0.0;
    let foreCapRotMOI = 0.0;
    if (this.isForeShoulderCapped()) {
      const ir = Math.max(this.getForeShoulderRadius() - this.getForeShoulderThickness(), 0);
      foreCapCG = ringCG(
        ir,
        0,
        -this.getForeShoulderLength(),
        this.getForeShoulderThickness() - this.getForeShoulderLength(),
        density,
      );
      foreCapVolume = ringVolume(ir, 0, this.getForeShoulderThickness());
      foreCapLongMOI = ringLongitudinalUnitInertia(ir, 0, this.getForeShoulderThickness()) * foreCapVolume;
      foreCapRotMOI += ringRotationalUnitInertia(ir, 0.0) * foreCapVolume;
    }

    let foreShoulderVolume = 0.0;
    let foreShoulderCG = Coord.ZERO;
    let foreShoulderLongMOI = 0.0;
    let foreShoulderRotMOI = 0.0;
    if (this.getForeShoulderLength() > MINFEATURE) {
      const or = this.getForeShoulderRadius();
      const ir = Math.max(this.getForeShoulderRadius() - this.getForeShoulderThickness(), 0);
      foreShoulderCG = ringCG(this.getForeShoulderRadius(), ir, -this.getForeShoulderLength(), 0, density);
      foreShoulderVolume = ringVolume(or, ir, this.getForeShoulderLength());
      foreShoulderLongMOI = ringLongitudinalUnitInertia(or, ir, this.getForeShoulderLength()) * foreShoulderVolume;
      foreShoulderRotMOI = ringRotationalUnitInertia(or, ir) * foreShoulderVolume;
    }

    let aftShoulderVolume = 0.0;
    let aftShoulderCG = Coord.ZERO;
    let aftShoulderLongMOI = 0.0;
    let aftShoulderRotMOI = 0.0;
    if (this.getAftShoulderLength() > MINFEATURE) {
      const or = this.getAftShoulderRadius();
      const ir = Math.max(this.getAftShoulderRadius() - this.getAftShoulderThickness(), 0);
      aftShoulderCG = ringCG(
        this.getAftShoulderRadius(),
        ir,
        this.getLength(),
        this.getLength() + this.getAftShoulderLength(),
        density,
      );
      aftShoulderVolume = ringVolume(or, ir, this.getAftShoulderLength());
      aftShoulderLongMOI = ringLongitudinalUnitInertia(or, ir, this.getAftShoulderLength()) * aftShoulderVolume;
      aftShoulderRotMOI = ringRotationalUnitInertia(or, ir) * aftShoulderVolume;
    }

    let aftCapVolume = 0.0;
    let aftCapCG = Coord.ZERO;
    let aftCapLongMOI = 0.0;
    let aftCapRotMOI = 0.0;
    if (this.isAftShoulderCapped()) {
      const ir = Math.max(this.getAftShoulderRadius() - this.getAftShoulderThickness(), 0);
      aftCapCG = ringCG(
        ir,
        0,
        this.getLength() + this.getAftShoulderLength() - this.getAftShoulderThickness(),
        this.getLength() + this.getAftShoulderLength(),
        density,
      );
      aftCapVolume = ringVolume(ir, 0, this.getAftShoulderThickness());
      // OpenRocket takes the aft cap's longitudinal inertia with the fore shoulder's thickness.
      aftCapLongMOI = ringLongitudinalUnitInertia(ir, 0, this.getForeShoulderThickness()) * aftCapVolume;
      aftCapRotMOI = ringRotationalUnitInertia(ir, 0.0) * aftCapVolume;
    }

    this.volume = foreCapVolume + foreShoulderVolume + transVolume + aftShoulderVolume + aftCapVolume;
    const cgx =
      foreCapCG.x * foreCapCG.w +
      foreShoulderCG.x * foreShoulderCG.w +
      transCG.x * transCG.w +
      aftShoulderCG.x * aftShoulderCG.w +
      aftCapCG.x * aftCapCG.w;
    const mass = foreCapCG.w + foreShoulderCG.w + transCG.w + aftShoulderCG.w + aftCapCG.w;
    if (mass < EPSILON) {
      this.cg = new Coord(0, 0, 0, 0);
      this.longitudinalUnitInertia = 0.0;
      this.rotationalUnitInertia = 0.0;
      return;
    }
    const cg = new Coord(cgx / mass, 0, 0, mass);
    this.cg = cg;
    foreCapLongMOI += pow2(cg.x - foreCapCG.x) * foreCapVolume;
    foreShoulderLongMOI += pow2(cg.x - foreShoulderCG.x) * foreShoulderVolume;
    transLongMOI += pow2(cg.x - transCG.x) * transVolume;
    aftShoulderLongMOI += pow2(cg.x - aftShoulderCG.x) * aftShoulderVolume;
    aftCapLongMOI += pow2(cg.x - aftCapCG.x) * aftCapVolume;
    const longMOI = foreCapLongMOI + foreShoulderLongMOI + transLongMOI + aftShoulderLongMOI + aftCapLongMOI;
    this.longitudinalUnitInertia = longMOI / this.volume;
    const rotMOI = foreCapRotMOI + foreShoulderRotMOI + transRotMOI + aftShoulderRotMOI + aftCapRotMOI;
    this.rotationalUnitInertia = rotMOI / this.volume;
  }

  override componentChanged(type: number): void {
    super.componentChanged(type);
    this.clipLength = -1;
  }
}

export class NoseCone extends Transition {
  private flipped = false;

  constructor(shape: Shape = SHAPES.ogive, length = 6 * DEFAULT_RADIUS, radius = DEFAULT_RADIUS) {
    super();
    super.setShapeType(shape);
    super.setThickness(0.002);
    super.setLength(length);
    super.setClipped(false);
    this.resetForeRadius();
    super.setAftRadiusAutomatic(false);
    super.setAftRadius(radius);
  }

  override getComponentName(): string {
    return defaultName('NoseCone.NoseCone');
  }

  getBaseRadius(): number {
    return this.flipped ? this.getForeRadius() : this.getAftRadius();
  }

  setBaseRadiusAutomatic(auto: boolean): void {
    if (this.flipped) this.setForeRadiusAutomatic(auto);
    else this.setAftRadiusAutomatic(auto);
  }

  setShoulderLength(length: number): void {
    if (this.flipped) this.setForeShoulderLength(length);
    else this.setAftShoulderLength(length);
  }

  setShoulderRadius(radius: number, doClamping = true): void {
    if (this.flipped) this.setForeShoulderRadius(radius, doClamping);
    else this.setAftShoulderRadius(radius, doClamping);
  }

  setShoulderThickness(thickness: number): void {
    if (this.flipped) this.setForeShoulderThickness(thickness);
    else this.setAftShoulderThickness(thickness);
  }

  setShoulderCapped(capped: boolean): void {
    if (this.flipped) this.setForeShoulderCapped(capped);
    else this.setAftShoulderCapped(capped);
  }

  isFlipped(): boolean {
    return this.flipped;
  }

  /** NoseCone.setFlipped: moves the base and shoulder to the other end through the clamping setters. */
  setFlipped(flipped: boolean, sanityCheck = true): void {
    if (this.flipped === flipped) return;
    const previousBypass = this.isBypassComponentChangeEvent();
    this.setBypassChangeEvent(true);
    if (flipped) {
      this.setForeRadius(this.getAftRadius());
      this.setForeRadiusAutomatic(this.isAftRadiusAutomatic(), sanityCheck);
      this.setForeShoulderLength(this.getAftShoulderLength());
      this.setForeShoulderRadius(this.getAftShoulderRadius());
      this.setForeShoulderThickness(this.getAftShoulderThickness());
      this.setForeShoulderCapped(this.isAftShoulderCapped());
      this.resetAftRadius();
    } else {
      this.setAftRadius(this.getForeRadius());
      this.setAftRadiusAutomatic(this.isForeRadiusAutomatic(), sanityCheck);
      this.setAftShoulderLength(this.getForeShoulderLength());
      this.setAftShoulderRadius(this.getForeShoulderRadius());
      this.setAftShoulderThickness(this.getForeShoulderThickness());
      this.setAftShoulderCapped(this.isForeShoulderCapped());
      this.resetForeRadius();
    }
    this.setBypassChangeEvent(previousBypass);
    this.flipped = flipped;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  private resetForeRadius(): void {
    this.setForeRadius(0);
    this.setForeRadiusAutomatic(false);
    this.setForeShoulderLength(0);
    this.setForeShoulderRadius(0);
    this.setForeShoulderThickness(0);
    this.setForeShoulderCapped(false);
  }

  private resetAftRadius(): void {
    this.setAftRadius(0);
    this.setAftRadiusAutomatic(false);
    this.setAftShoulderLength(0);
    this.setAftShoulderRadius(0);
    this.setAftShoulderThickness(0);
    this.setAftShoulderCapped(false);
  }

  override isClipped(): boolean {
    return false;
  }

  /** A no-op on a nose cone; only the constructor reaches Transition's setter. */
  override setClipped(_c: boolean): void {}
}

export class BodyTube extends SymmetricComponent implements MotorMount {
  readonly isMotorMountKind = true;
  motorConfig: MotorConfig | null = null;
  private outerRadius = 0;
  private autoRadius = false;
  private refComp: SymmetricComponent | null = null;
  private overhang = 0;
  private isActingMount = false;

  constructor(length: number, radius: number, thickness: number) {
    super();
    this.outerRadius = Math.max(radius, 0);
    this.length = Math.max(length, 0);
    this.filled = false;
    this.thickness = thickness;
  }

  getComponentName(): string {
    return defaultName('BodyTube.BodyTube');
  }

  /** Pods, parallel stages, internal parts, and outer parts that are not body parts. */
  isCompatible(c: RocketComponent): boolean {
    return c.isRingAssembly() || c.isInternalComponent() || (c.isExternalComponent() && !c.isBodyComponent());
  }

  /** BodyTube.addChild: a tube fin set with no wall of its own takes this tube's. */
  override addChild(component: RocketComponent): void {
    super.addChild(component);
    component.onAttachedToBodyTube(() => this.getThickness());
  }

  getOuterRadius(): number {
    if (this.autoRadius) this.outerRadius = this.getAutoOuterRadius();
    return this.outerRadius;
  }

  private getAutoOuterRadius(): number {
    let r = -1;
    let c = this.getPreviousSymmetricComponent();
    if (c !== null && !c.usesNextCompAutomatic()) {
      r = c.frontAutoRadius();
      if (r >= 0) this.refComp = c;
    }
    if (r < 0) {
      c = this.getNextSymmetricComponent();
      if (c !== null && !c.usesPreviousCompAutomatic()) {
        r = c.rearAutoRadius();
        if (r >= 0) this.refComp = c;
      }
    }
    if (r < 0) {
      this.refComp = null;
      r = DEFAULT_RADIUS;
    }
    return r;
  }

  setOuterRadius(radius: number): void {
    if (this.outerRadius === radius && this.autoRadius === false) return;
    this.autoRadius = false;
    this.outerRadius = Math.max(radius, 0);
    if (this.thickness > this.outerRadius) this.thickness = this.outerRadius;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  isOuterRadiusAutomatic(): boolean {
    return this.autoRadius;
  }

  setOuterRadiusAutomatic(auto: boolean): void {
    if (this.autoRadius === auto) return;
    this.autoRadius = auto;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  usesPreviousCompAutomatic(): boolean {
    return this.isOuterRadiusAutomatic() && this.refComp === this.getPreviousSymmetricComponent();
  }

  usesNextCompAutomatic(): boolean {
    return this.isOuterRadiusAutomatic() && this.refComp === this.getNextSymmetricComponent();
  }

  getAftRadius(): number {
    return this.getOuterRadius();
  }

  getForeRadius(): number {
    return this.getOuterRadius();
  }

  isAftRadiusAutomatic(): boolean {
    return this.isOuterRadiusAutomatic();
  }

  isForeRadiusAutomatic(): boolean {
    return this.isOuterRadiusAutomatic();
  }

  protected getFrontAutoRadius(): number {
    if (this.isOuterRadiusAutomatic()) {
      const c = this.getPreviousSymmetricComponent();
      return c !== null ? c.frontAutoRadius() : -1;
    }
    return this.getOuterRadius();
  }

  protected getRearAutoRadius(): number {
    if (this.isOuterRadiusAutomatic()) {
      const c = this.getNextSymmetricComponent();
      return c !== null ? c.rearAutoRadius() : -1;
    }
    return this.getOuterRadius();
  }

  getInnerRadius(): number {
    if (this.filled) return 0;
    return Math.max(this.getOuterRadius() - this.thickness, 0);
  }

  getRadiusAt(_x: number): number {
    return this.getOuterRadius();
  }

  getInnerRadiusAt(_x: number): number {
    if (this.filled) return 0.0;
    return Math.max(this.getOuterRadius() - this.thickness, 0);
  }

  override getComponentCG(): Coord {
    return new Coord(this.length / 2, 0, 0, this.getComponentMass());
  }

  override getComponentWetArea(): number {
    return Math.PI * this.getOuterRadius() * 2 * this.getLength();
  }

  /** BodyTube.getComponentPlanformArea; the planform center stays SymmetricComponent's integral. */
  override getComponentPlanformArea(): number {
    return this.getOuterRadius() * 2 * this.getLength();
  }

  override getLongitudinalUnitInertia(): number {
    return (3 * (pow2(this.getOuterRadius()) + pow2(this.getInnerRadius())) + pow2(this.getLength())) / 12;
  }

  override getRotationalUnitInertia(): number {
    return (pow2(this.getInnerRadius()) + pow2(this.getOuterRadius())) / 2;
  }

  override instanceBoxX(): readonly [number, number] {
    const length = this.getLength();
    this.getOuterRadius();
    return [Math.min(0, length), Math.max(0, length)];
  }

  override getComponentVolume(): number {
    const r = this.getOuterRadius();
    if (this.filled) return filledVolume(r, this.length);
    return filledVolume(r, this.length) - filledVolume(this.getInnerRadiusAt(0), this.length);
  }

  // ---- motor mount ----

  isMotorMount(): boolean {
    return this.isActingMount;
  }

  setMotorMount(active: boolean): void {
    if (this.isActingMount === active) return;
    this.isActingMount = active;
    this.fireComponentChangeEvent(MOTOR_CHANGE);
  }

  /** setMotorConfig: a loaded motor makes the tube a mount, with no change event. */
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

const filledVolume = (r: number, l: number): number => Math.PI * r * r * l;
