// The base of OpenRocket's component tree (rocketcomponent/RocketComponent.java, ComponentAssembly, AxialStage,
// Rocket, ExternalComponent, InternalComponent, StructuralComponent, FlightConfiguration), reduced to what mass,
// inertia and the bounding length depend on.
//
// A part's own position is only ever along the axis; its copies (offsets and roll angles) carry y and z, which the
// instance map and the mass calculation compose as full Transformations. getComponentLocations stays x only: every
// transformation here is a translation plus rolls about the axis, whose first row is exactly [1, 0, 0]. Setters keep
// OpenRocket's early returns and clamps, which are order dependent; change events run the same update pass OpenRocket
// runs, because positions and caches are only refreshed there.
import { Coord, Transformation, equals, must } from "./math";
import type { CurveMotor } from "./motor";
import { CD_BODY_NONE } from "../layout.generated";

export type AxialMethod = "absolute" | "after" | "top" | "middle" | "bottom";

/**
 * position/AxialMethod.getAsPosition, in the Java source's operation order. The TeaVM JavaScript build (or-js) prints
 * BOTTOM's `offset + (outerLength - innerLength)` without its parentheses, so it can differ from this by rounding.
 */
export function asPosition(
  method: AxialMethod,
  offset: number,
  innerLength: number,
  outerLength: number,
): number {
  switch (method) {
    case "absolute":
    case "top":
      return offset;
    case "after":
      return outerLength + offset;
    case "middle":
      return offset + (outerLength - innerLength) / 2;
    case "bottom":
      return offset + (outerLength - innerLength);
  }
}

/** position/AxialMethod.getAsOffset, in the Java source's order; or-js drops BOTTOM's parentheses here too. */
export function asOffset(
  method: AxialMethod,
  position: number,
  innerLength: number,
  outerLength: number,
): number {
  switch (method) {
    case "absolute":
    case "top":
      return position;
    case "after":
      return position - outerLength;
    case "middle":
      return position + (innerLength - outerLength) / 2;
    case "bottom":
      return position + (innerLength - outerLength);
  }
}

/** ComponentChangeEvent types, as bit flags. */
export const MASS_CHANGE = 1;
export const AERODYNAMIC_CHANGE = 2;
export const BOTH_CHANGE = MASS_CHANGE | AERODYNAMIC_CHANGE;
export const NONFUNCTIONAL_CHANGE = 4;
export const TREE_CHANGE = 8;
export const TREE_CHANGE_CHILDREN = 16;
export const MOTOR_CHANGE = 32;

export type MaterialType = "bulk" | "surface" | "line";

/** material/Material, as far as mass goes. */
export class Material {
  constructor(
    readonly type: MaterialType,
    readonly name: string,
    readonly density: number,
  ) {}

  /** Material.equals: same type and name, density within MathUtil.equals. */
  equals(o: Material | null): boolean {
    return (
      o !== null &&
      o.type === this.type &&
      o.name === this.name &&
      equals(o.density, this.density)
    );
  }
}

/** The shim Databases' densities for the materials OpenRocket's preferences default to. */
export const DEFAULT_BULK = new Material("bulk", "Cardboard", 680);
export const DEFAULT_SURFACE = new Material("surface", "Ripstop nylon", 0.067);
export const DEFAULT_LINE = new Material(
  "line",
  "Elastic cord (round 2 mm, 1/16 in)",
  0.0018,
);
export const DELRIN = new Material("bulk", "Delrin", 1420);

/** The engine's translator is a bare DebugTranslator, so every default name is its key in brackets. */
export const defaultName = (key: string): string => `[${key}]`;

/** Java's `\s`, which is narrower than JavaScript's. */
const BLANK = /^[ \t\n\v\f\r]*$/;

/** A motor mount's single flight configuration (motor/MotorConfiguration). */
export interface MotorConfig {
  motor: CurveMotor | null;
  ignitionEvent: string;
  ignitionDelay: number;
  /** s: Infinity for a plugged motor (Motor.PLUGGED_DELAY). */
  ejectionDelay: number;
  /** m: the nozzle exit diameter for powered base drag; 0 when unknown. */
  nozzleExitDiameter: number;
  /** m: the motor's published exit, flown in place of a blank stage exit on the MMRocket model; 0 when none. */
  publishedNozzleExit?: number;
}

export abstract class RocketComponent {
  parent: RocketComponent | null = null;
  readonly children: RocketComponent[] = [];
  name: string;
  protected length = 0;
  protected axialMethod: AxialMethod;
  protected axialOffset = 0;
  /** position.getX(), relative to the parent's front. */
  protected positionX = 0;
  protected overrideMass = 0;
  protected massOverridden = false;
  private overrideSubcomponentsMass = false;
  private overrideCGX = 0;
  private cgOverridden = false;
  private overrideSubcomponentsCG = false;
  private overrideCD = 0;
  private cdOverridden = false;
  private overrideSubcomponentsCD = false;
  /**
   * astra's own: an overridden CD that follows the airframe's drag, as mmrocket-sim flies its shroud and protuberance
   * carriers (AeroPart.cd_body_*). Only the app's lowering of those parts sets it.
   */
  cdBody = {
    mode: CD_BODY_NONE,
    includesBase: true,
    ratio: Number.NaN,
    referenceRadius: Number.NaN,
  };
  private bypassChangeEvent = false;
  /** getComponentLocations()[0].getX(), cached as OpenRocket caches the locations. */
  private cachedLocationX: number | null = null;

  constructor(axialMethod: AxialMethod) {
    this.name = this.getComponentName();
    this.axialMethod = axialMethod;
  }

  abstract getComponentName(): string;
  abstract getComponentMass(): number;
  abstract getComponentCG(): Coord;
  abstract isMassive(): boolean;
  abstract isCompatible(c: RocketComponent): boolean;

  /** Inertia about the part's own axis, per unit mass (getRotationalUnitInertia). */
  abstract getRotationalUnitInertia(): number;
  /** Inertia about a transverse axis through the part's CG, per unit mass (getLongitudinalUnitInertia). */
  abstract getLongitudinalUnitInertia(): number;

  /** isAerodynamic: outer parts count toward the aerodynamic length. */
  isAerodynamic(): boolean {
    return false;
  }

  /**
   * BoxBounded.getInstanceBoundingBox, x extent only, in the part's own frame; null for an empty box. Every class
   * here is BoxBounded except the mass objects, which take the legacy path (legacyBoundsX).
   */
  instanceBoxX(): readonly [number, number] | null {
    return null;
  }

  /** getComponentBounds for the parts that are not BoxBounded; null for a BoxBounded part. */
  legacyBoundsX(): readonly [number, number] | null {
    return null;
  }

  /** The class families isCompatible tests: BodyComponent, InternalComponent, ExternalComponent. */
  isBodyComponent(): boolean {
    return false;
  }

  isInternalComponent(): boolean {
    return false;
  }

  isExternalComponent(): boolean {
    return false;
  }

  /** PodSet or ParallelStage: the assemblies a body tube accepts. */
  isRingAssembly(): boolean {
    return false;
  }

  /** FreeformFinSet: the one fin shape a nose cone or transition accepts. */
  isFreeformFinSet(): boolean {
    return false;
  }

  /**
   * For a RingInstanceable assembly (pod set, parallel stage): getRadiusMethod().getRadius(getParent(), c,
   * getRadiusOffset()), how far its copies sit off its parent's axis as seen from c. Null for anything else.
   */
  ringRadiusFor(_c: RocketComponent): number | null {
    return null;
  }

  /** RadiusPositionable.getBoundingRadius, or null for a component that is not RadiusPositionable. */
  boundingRadius(): number | null {
    return null;
  }

  /** BodyTube.addChild's hook: a tube fin set with no wall of its own takes the tube's. */
  onAttachedToBodyTube(_tubeThickness: () => number): void {}

  getName(): string {
    return this.name;
  }

  setName(name: string): void {
    if (this.name === name) return;
    this.name = BLANK.test(name) ? this.getComponentName() : name;
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  getLength(): number {
    return this.length;
  }

  getAxialMethod(): AxialMethod {
    return this.axialMethod;
  }

  getPositionX(): number {
    return this.positionX;
  }

  getAxialFront(): number {
    return this.positionX;
  }

  getInstanceCount(): number {
    return 1;
  }

  /** getInstanceOffsets: each copy's place relative to this part's reference point. */
  getInstanceOffsets(): Coord[] {
    return [Coord.ZERO];
  }

  getInstanceOffsetsX(): number[] {
    return this.getInstanceOffsets().map((o) => o.x);
  }

  /** getInstanceAngles: each copy's roll about the axis. */
  getInstanceAngles(): number[] {
    return new Array<number>(this.getInstanceCount()).fill(0);
  }

  /** getPosition(): only ever moved along the axis. */
  getPosition(): Coord {
    return new Coord(this.positionX, 0, 0, 0);
  }

  /** getInstanceLocations: position plus each offset. */
  getInstanceLocations(): Coord[] {
    const center = this.getPosition();
    return this.getInstanceOffsets().map((o) => center.add(o));
  }

  getInstanceLocationsX(): number[] {
    return this.getInstanceLocations().map((l) => l.x);
  }

  isAfter(): boolean {
    return this.axialMethod === "after";
  }

  // ---- overrides ----

  /** getMass: the override if set, else the part's own mass. */
  getMass(): number {
    if (this.massOverridden) return this.overrideMass;
    return this.getComponentMass();
  }

  /** getSectionMass: this part and everything under it, stopping at a subtree mass override. */
  getSectionMass(): number {
    let massSubtotal = this.getMass();
    if (this.massOverridden && this.overrideSubcomponentsMass)
      return massSubtotal;
    for (const rc of this.children) massSubtotal += rc.getSectionMass();
    return massSubtotal;
  }

  /** getCG: the possibly overridden CG, weighted with the possibly overridden mass. */
  getCG(): Coord {
    if (this.cgOverridden)
      return this.getOverrideCG().setWeight(this.getMass());
    if (this.massOverridden)
      return this.getComponentCG().setWeight(this.getMass());
    return this.getComponentCG();
  }

  getOverrideCG(): Coord {
    if (!this.isCGOverridden()) this.overrideCGX = this.getComponentCG().x;
    return this.getComponentCG().setX(this.overrideCGX);
  }

  getOverrideMass(): number {
    if (!this.isMassOverridden()) this.overrideMass = this.getComponentMass();
    return this.overrideMass;
  }

  setOverrideMass(m: number): void {
    if (equals(m, this.overrideMass)) return;
    this.overrideMass = Math.max(m, 0);
    if (this.massOverridden) this.fireComponentChangeEvent(MASS_CHANGE);
  }

  isMassOverridden(): boolean {
    return this.massOverridden;
  }

  setMassOverridden(o: boolean): void {
    if (this.massOverridden === o) return;
    this.massOverridden = o;
    if (!this.massOverridden) this.overrideMass = this.getComponentMass();
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getOverrideCGX(): number {
    if (!this.isCGOverridden()) this.overrideCGX = this.getComponentCG().x;
    return this.overrideCGX;
  }

  setOverrideCGX(x: number): void {
    if (equals(this.overrideCGX, x)) return;
    this.overrideCGX = x;
    this.fireComponentChangeEvent(
      this.isCGOverridden() ? MASS_CHANGE : NONFUNCTIONAL_CHANGE,
    );
  }

  isCGOverridden(): boolean {
    return this.cgOverridden;
  }

  setCGOverridden(o: boolean): void {
    if (this.cgOverridden === o) return;
    this.cgOverridden = o;
    if (!this.cgOverridden) this.overrideCGX = this.getComponentCG().x;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  /** getOverrideCD, as the drag calculator reads it: only while the CD is overridden. */
  getOverrideCD(): number {
    return this.overrideCD;
  }

  /** setOverrideCD: a value within tolerance of the current one is ignored. */
  setOverrideCD(x: number): void {
    if (equals(this.overrideCD, x)) return;
    this.overrideCD = x;
  }

  isCDOverridden(): boolean {
    return this.cdOverridden;
  }

  setCDOverridden(o: boolean): void {
    this.cdOverridden = o;
  }

  isSubcomponentsOverriddenCD(): boolean {
    return this.overrideSubcomponentsCD;
  }

  setSubcomponentsOverriddenCD(o: boolean): void {
    this.overrideSubcomponentsCD = o;
  }

  /** isCDOverriddenByAncestor: an ancestor overrides its CD with its subcomponents'. */
  isCDOverriddenByAncestor(): boolean {
    const p = this.parent;
    return (
      p !== null &&
      (p.isCDOverriddenByAncestor() ||
        (p.isCDOverridden() && p.isSubcomponentsOverriddenCD()))
    );
  }

  /** getAssembly: the nearest stage or pod set, this part included. */
  getAssembly(): ComponentAssembly {
    if (this instanceof ComponentAssembly) return this;
    for (let cur = this.parent; cur !== null; cur = cur.parent) {
      if (cur instanceof ComponentAssembly) return cur;
    }
    throw new Error(
      "getAssembly() called on hierarchy without a ComponentAssembly.",
    );
  }

  isSubcomponentsOverriddenMass(): boolean {
    return this.overrideSubcomponentsMass;
  }

  setSubcomponentsOverriddenMass(o: boolean): void {
    if (this.overrideSubcomponentsMass === o) return;
    this.overrideSubcomponentsMass = o;
    this.fireComponentChangeEvent(MASS_CHANGE | TREE_CHANGE_CHILDREN);
  }

  isSubcomponentsOverriddenCG(): boolean {
    return this.overrideSubcomponentsCG;
  }

  setSubcomponentsOverriddenCG(o: boolean): void {
    if (this.overrideSubcomponentsCG === o) return;
    this.overrideSubcomponentsCG = o;
    this.fireComponentChangeEvent(MASS_CHANGE | TREE_CHANGE_CHILDREN);
  }

  // ---- tree ----

  getRoot(): RocketComponent {
    if (this.parent === null) return this;
    let gp = this.parent;
    while (gp.parent !== null) gp = gp.parent;
    return gp;
  }

  getRocket(): Rocket {
    const r = this.getRoot();
    if (r instanceof Rocket) return r;
    throw new Error(
      `getRocket() called with root component ${r.getComponentName()}`,
    );
  }

  getStage(): AxialStage {
    if (this instanceof AxialStage) return this;
    for (let cur = this.parent; cur !== null; cur = cur.parent) {
      if (cur instanceof AxialStage) return cur;
    }
    throw new Error("getStage() called on hierarchy without an AxialStage.");
  }

  getStageNumber(): number {
    return this.getStage().getStageNumber();
  }

  /** RocketComponent.addChild(component): appends, refusing what isCompatible refuses. */
  addChild(component: RocketComponent): void {
    if (component.parent !== null)
      throw new Error(
        `component ${component.getComponentName()} is already in a tree`,
      );
    if (!this.isCompatible(component)) {
      throw new Error(
        `Component: ${component.getComponentName()} not currently compatible with component: ${this.getComponentName()}`,
      );
    }
    this.children.push(component);
    component.parent = this;
    const root = this.getRoot();
    if (root instanceof Rocket) {
      // Any part added can carry stages of its own (a body tube with pods, a stage with boosters).
      root.invalidateStages();
      if (component instanceof AxialStage) root.trackStage(component);
    }
  }

  /** iterator(returnSelf): depth first, pre-order. */
  *iterate(returnSelf: boolean): Generator<RocketComponent> {
    if (returnSelf) yield this;
    for (const c of this.children) yield* c.iterate(true);
  }

  // ---- events ----

  setBypassChangeEvent(v: boolean): void {
    this.bypassChangeEvent = v;
  }

  isBypassComponentChangeEvent(): boolean {
    return this.bypassChangeEvent;
  }

  fireComponentChangeEvent(type: number): void {
    if (this.parent === null || this.bypassChangeEvent) return;
    this.getRoot().fireComponentChangeEvent(type);
  }

  /** Run on every component, in tree order, for each change event the rocket relays. */
  componentChanged(_type: number): void {
    this.clearCoordinateCaches();
    this.update();
  }

  protected clearCoordinateCaches(): void {
    this.cachedLocationX = null;
  }

  // ---- positioning ----

  /** getAxialOffset(AxialMethod): side-effect free. */
  getAxialOffsetAs(method: AxialMethod): number {
    let parentLength = 0;
    if (this.parent !== null && !(this.parent instanceof Rocket))
      parentLength = this.parent.getLength();
    if (method === "absolute") return this.getLocationX();
    return asOffset(method, this.positionX, this.getLength(), parentLength);
  }

  getAxialOffset(): number {
    return this.axialOffset;
  }

  setAxialMethod(method: AxialMethod): void {
    if (method === this.axialMethod) return;
    this.axialMethod = method;
    this.axialOffset = this.getAxialOffsetAs(method);
  }

  setAxialOffset(offset: number): void {
    this.setAxialOffsetWith(this.axialMethod, offset);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  protected setAxialOffsetWith(method: AxialMethod, offset: number): void {
    let newX: number;
    if (this.parent === null) {
      newX = offset;
    } else if (method === "absolute") {
      newX = offset - this.parent.getLocationX();
    } else if (this.isAfter()) {
      this.setAfter();
      return;
    } else {
      newX = asPosition(
        method,
        offset,
        this.getLength(),
        this.parent.getLength(),
      );
    }
    // Snapped to zero under 1 micron, as RocketComponent.setAxialOffset does.
    const SNAP = 0.000001;
    if (SNAP > Math.abs(newX)) newX = 0.0;
    else if (Number.isNaN(newX))
      throw new Error(
        `setAxialOffset is broken -- attempted to update as NaN: ${this.name}`,
      );
    this.axialMethod = method;
    this.axialOffset = offset;
    this.positionX = newX;
  }

  /** Package-private in OpenRocket: ComponentAssembly.updateChildSequence calls it on its children. */
  setAfter(): void {
    if (this.parent === null) return;
    this.axialMethod = "after";
    this.axialOffset = 0.0;
    const thisIndex = this.parent.children.indexOf(this);
    if (thisIndex === 0) {
      this.positionX = 0.0;
    } else if (thisIndex > 0) {
      const config = this.getRocket().config;
      let idx = thisIndex - 1;
      let reference = this.parent.children[idx]!;
      while (!config.isComponentActive(reference) && idx > 0) {
        idx--;
        reference = this.parent.children[idx]!;
      }
      if (!config.isComponentActive(reference)) {
        this.positionX = 0.0;
        return;
      }
      const refLength = reference.getLength();
      const refRelX = reference.getPositionX();
      this.positionX = refRelX + refLength;
    }
  }

  update(): void {
    this.setAxialOffsetWith(this.axialMethod, this.axialOffset);
  }

  /** getComponentLocations()[0].getX(): the first copy's front, from the nose tip. */
  getLocationX(): number {
    if (this.cachedLocationX !== null) return this.cachedLocationX;
    let x: number;
    if (this.parent === null) {
      x = this.getInstanceOffsetsX()[0]!;
    } else {
      // parentPositions[0].add(rotation.transform(instanceLocations[0])): the rotation leaves x untouched.
      x = this.parent.getLocationX() + this.getInstanceLocationsX()[0]!;
    }
    this.cachedLocationX = x;
    return x;
  }

  /**
   * getComponentLocations' x: every copy's front from the nose tip, each parent copy's own copies in turn (a rotation
   * about the axis leaves x as it is).
   */
  getComponentLocationsX(): number[] {
    if (this.parent === null) return this.getInstanceOffsetsX();
    const own = this.getInstanceLocationsX();
    return this.parent
      .getComponentLocationsX()
      .flatMap((p) => own.map((x) => p + x));
  }

  /** toRelative(c, dest)[0].getX() for a point at x along this component. */
  toRelativeX(x: number, dest: RocketComponent): number {
    const destX = dest.getLocationX();
    const sourceX = this.getLocationX();
    return sourceX + x - destX;
  }
}

export abstract class ComponentAssembly extends RocketComponent {
  constructor(axialMethod: AxialMethod = "after") {
    super(axialMethod);
  }

  getComponentCG(): Coord {
    return Coord.ZERO;
  }

  getComponentMass(): number {
    return 0;
  }

  getRotationalUnitInertia(): number {
    return 0;
  }

  getLongitudinalUnitInertia(): number {
    return 0;
  }

  isMassive(): boolean {
    return false;
  }

  override update(): void {
    this.updateBounds();
    if (this.isAfter()) this.setAfter();
    else super.update();
    this.updateChildSequence();
  }

  /** ComponentAssembly.setAxialOffset: the length is refreshed before the offset becomes a position. */
  override setAxialOffset(offset: number): void {
    this.updateBounds();
    this.setAxialOffsetWith(this.axialMethod, offset);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  /** The length is the sum of the AFTER-placed children. */
  updateBounds(): void {
    this.length = 0;
    for (const c of this.children)
      if (c.isAfter()) this.length += c.getLength();
  }

  protected updateChildSequence(): void {
    for (const c of this.children)
      if (c.getAxialMethod() === "after") c.setAfter();
  }
}

/** StageSeparationConfiguration.SeparationEvent, by the facade's key. */
export type SeparationEvent =
  | "launch"
  | "ignition"
  | "burnout"
  | "ejection"
  | "upperignition"
  | "altitudeascending"
  | "apogee"
  | "altitudedescending"
  | "never";

export class AxialStage extends ComponentAssembly {
  private stageNumber = 0;
  /** m: the stage's nozzle exit diameter, applied to its motors as they are set (0 when unknown). */
  nozzleExitDiameter = 0;
  /** StageSeparationConfiguration's defaults: at the stage's own ejection charge, no delay, 200 m. */
  separationEvent: SeparationEvent = "ejection";
  /** s. */
  separationDelay = 0;
  /** m above the launch site. */
  separationAltitude = 200;

  constructor() {
    super("after");
  }

  getComponentName(): string {
    return defaultName("Stage.Stage");
  }

  isCompatible(c: RocketComponent): boolean {
    return c.isBodyComponent();
  }

  override isAfter(): boolean {
    return true;
  }

  override getStageNumber(): number {
    return this.stageNumber;
  }

  setStageNumber(n: number): void {
    this.stageNumber = n;
  }
}

/** The selected FlightConfiguration: stage activeness. Motors live on their mounts. */
/** An InstanceContext: one copy of an active part, where it is, and where its parent's copy is. */
export interface InstanceContext {
  component: RocketComponent;
  instanceNumber: number;
  transform: Transformation;
  parentTransform: Transformation;
}

/** An x extent; min above max means empty (BoundingBox starts inverted). */
interface ExtentX {
  min: number;
  max: number;
}

const emptyExtent = (): ExtentX => ({
  min: Number.MAX_VALUE,
  max: -Number.MAX_VALUE,
});

function updateExtent(e: ExtentX, x: number): void {
  if (e.min > x) e.min = x;
  if (e.max < x) e.max = x;
}

function mergeExtent(into: ExtentX, other: ExtentX): void {
  if (other.min > other.max) return;
  updateExtent(into, other.min);
  updateExtent(into, other.max);
}

export class FlightConfiguration {
  private readonly inactive = new Set<number>();
  /** The bounds cache: OpenRocket recomputes it only after a change event or a stage toggle. */
  private bounds: {
    length: number;
    lengthAerodynamic: number;
    maxXAerodynamic: number;
  } | null = null;
  /** getActiveInstances' answer, kept while a compile that moves no part reads it (memoizeInstances). */
  private instances: Map<RocketComponent, InstanceContext[]> | null = null;
  private memoizing = false;

  constructor(private readonly rocket: Rocket) {}

  invalidateBounds(): void {
    this.bounds = null;
    this.instances = null;
  }

  /**
   * `run` with getActiveInstances answered once and kept until it returns or a stage is toggled: for a compile that
   * reads the instances many times and moves no part while it does. Its callers only read the map.
   */
  memoizeInstances<T>(run: () => T): T {
    if (this.memoizing) return run();
    this.memoizing = true;
    try {
      return run();
    } finally {
      this.memoizing = false;
      this.instances = null;
    }
  }

  /** The bounds cache, to be put back by restoreBounds. */
  cachedBounds(): unknown {
    return this.bounds;
  }

  restoreBounds(saved: unknown): void {
    this.bounds = saved as typeof this.bounds;
  }

  /**
   * getActiveInstances (getActiveContextListAt): every copy of every active part, in tree order, keyed by part in
   * order of first appearance. Each step composes parent, then position, then offset, then roll.
   */
  getActiveInstances(): Map<RocketComponent, InstanceContext[]> {
    if (this.instances !== null) return this.instances;
    const map = new Map<RocketComponent, InstanceContext[]>();
    const visit = (
      component: RocketComponent,
      parentTransform: Transformation,
    ): void => {
      const instanceCount = component.getInstanceCount();
      const allOffsets = component.getInstanceOffsets();
      const allAngles = component.getInstanceAngles();
      const componentTransform = parentTransform.applyTransformation(
        Transformation.translation(component.getPosition()),
      );
      for (let i = 0; i < instanceCount; i++) {
        const current = componentTransform
          .applyTransformation(Transformation.translation(allOffsets[i]!))
          .applyTransformation(Transformation.rotateX(allAngles[i]!));
        if (this.isComponentActive(component)) {
          let list = map.get(component);
          if (list === undefined) map.set(component, (list = []));
          list.push({
            component,
            instanceNumber: i,
            transform: current,
            parentTransform,
          });
        }
        for (const child of component.children) visit(child, current);
      }
    };
    visit(this.rocket, Transformation.IDENTITY);
    if (this.memoizing) this.instances = map;
    return map;
  }

  /** getLength: the x span of every active part's bounds. */
  getLength(): number {
    return this.calculateBounds().length;
  }

  /** getBounds' largest x: the aft end of the aerodynamic parts' bounding box. */
  getMaxXAerodynamic(): number {
    return this.calculateBounds().maxXAerodynamic;
  }

  /** getLengthAerodynamic: the same over the outer (aerodynamic) parts only. */
  getLengthAerodynamic(): number {
    return this.calculateBounds().lengthAerodynamic;
  }

  /**
   * FlightConfiguration.calculateBounds. A BoxBounded part's box is moved by each copy's transformation. The mass
   * objects take the legacy path, whose transformed copy is discarded: their own-frame bounds count, once.
   */
  private calculateBounds(): {
    length: number;
    lengthAerodynamic: number;
    maxXAerodynamic: number;
  } {
    if (this.bounds !== null) return this.bounds;
    const rocketAero = emptyExtent();
    const rocketAll = emptyExtent();
    for (const [component, contexts] of this.getActiveInstances()) {
      const compAero = emptyExtent();
      const compAll = emptyExtent();
      const legacy = component.legacyBoundsX();
      if (legacy === null) {
        const box = component.instanceBoxX();
        if (box === null) continue;
        for (const context of contexts) {
          const min = context.transform.transform(new Coord(box[0], 0, 0)).x;
          const max = context.transform.transform(new Coord(box[1], 0, 0)).x;
          if (component.isAerodynamic()) {
            updateExtent(compAero, min);
            updateExtent(compAero, max);
          }
          updateExtent(compAll, min);
          updateExtent(compAll, max);
        }
      } else {
        for (const x of legacy) {
          if (component.isAerodynamic()) updateExtent(compAero, x);
          updateExtent(compAll, x);
        }
      }
      mergeExtent(rocketAero, compAero);
      mergeExtent(rocketAll, compAll);
    }
    const span = (e: ExtentX): number => (e.min > e.max ? 0 : e.max - e.min);
    this.bounds = {
      length: span(rocketAll),
      lengthAerodynamic: span(rocketAero),
      // getBoundingBoxAerodynamic: an empty box reads as one from the origin to x = 1.
      maxXAerodynamic: rocketAero.min > rocketAero.max ? 1 : rocketAero.max,
    };
    return this.bounds;
  }

  /** isStageActive: stage -1 is the rocket itself; a stage with no children is never active. */
  isStageActive(stageNumber: number): boolean {
    if (stageNumber === -1) return true;
    const stage = this.rocket.getStageByNumber(stageNumber);
    return (
      stage !== null &&
      stage.children.length > 0 &&
      !this.inactive.has(stageNumber)
    );
  }

  isComponentActive(c: RocketComponent): boolean {
    return this.isStageActive(c.getStageNumber());
  }

  /** clearAllStages: every stage inactive. */
  clearAllStages(): void {
    for (const s of this.rocket.getStages())
      this.inactive.add(s.getStageNumber());
    this.invalidateBounds();
  }

  /** _setStageActive(n, active, false): the stage alone, as clearStagesBelow and clearStagesAbove set them. */
  setStageFlag(stageNumber: number, active: boolean): void {
    if (active) this.inactive.delete(stageNumber);
    else this.inactive.add(stageNumber);
    this.invalidateBounds();
  }

  /** _setStageActive(n, active, true): sub-stages follow. */
  setStageActive(stageNumber: number, active: boolean): void {
    const stage = this.rocket.getStageByNumber(stageNumber);
    if (stage === null) return;
    const apply = (n: number) =>
      active ? this.inactive.delete(n) : this.inactive.add(n);
    apply(stageNumber);
    for (const sub of stage.iterate(false))
      if (sub instanceof AxialStage) apply(sub.getStageNumber());
    this.invalidateBounds();
  }

  /** getActiveStages, in stage-number order. */
  getActiveStages(): AxialStage[] {
    return this.rocket
      .getStages()
      .filter((s) => this.isStageActive(s.getStageNumber()));
  }

  /** getActiveComponents: breadth first from each active stage, never crossing into another stage. */
  getActiveComponents(): RocketComponent[] {
    const queue: RocketComponent[] = [...this.getActiveStages()];
    const out: RocketComponent[] = [];
    while (queue.length > 0) {
      const c = must(queue.shift(), "queued part");
      out.push(c);
      for (const child of c.children)
        if (!(child instanceof AxialStage)) queue.push(child);
    }
    return out;
  }
}

export class Rocket extends ComponentAssembly {
  eventsEnabled = false;
  readonly config: FlightConfiguration = new FlightConfiguration(this);
  /**
   * Every stage in tree order, kept until the tree changes: isStageActive reads it for every part it is asked about.
   * The list depends only on which parts are stages and where they sit, so only addChild, the one way a part joins the
   * tree, voids it; which stages are active, and the numbers they carry, are read from the stages themselves.
   */
  private stages: readonly AxialStage[] | null = null;

  constructor() {
    super("absolute");
  }

  getComponentName(): string {
    return defaultName("Rocket.compname.Rocket");
  }

  isCompatible(c: RocketComponent): boolean {
    return c instanceof AxialStage;
  }

  override getStageNumber(): number {
    return -1;
  }

  /** Rocket.getLength(): the selected configuration's bounding length. */
  override getLength(): number {
    return this.config.getLength();
  }

  /** Rocket.update(): stage numbers, never a position. */
  override update(): void {
    this.updateStageNumbers();
  }

  trackStage(_stage: AxialStage): void {
    this.updateStageNumbers();
  }

  /** Stages are numbered in tree order (updateStageNumbers). */
  private updateStageNumbers(): void {
    let n = 0;
    for (const c of this.iterate(false))
      if (c instanceof AxialStage) c.setStageNumber(n++);
  }

  invalidateStages(): void {
    this.stages = null;
  }

  getStages(): readonly AxialStage[] {
    if (this.stages === null) {
      const out: AxialStage[] = [];
      for (const c of this.iterate(false))
        if (c instanceof AxialStage) out.push(c);
      this.stages = out;
    }
    return this.stages;
  }

  getStageByNumber(n: number): AxialStage | null {
    return this.getStages().find((s) => s.getStageNumber() === n) ?? null;
  }

  /** enableEvents(): turns events on and runs one aerodynamic and mass change through the tree. */
  enableEvents(): void {
    if (this.eventsEnabled) return;
    this.eventsEnabled = true;
    this.fireComponentChangeEvent(BOTH_CHANGE);
    this.update();
  }

  /** Rocket.fireComponentChangeEvent: every component, in tree order, sees the change. */
  override fireComponentChangeEvent(type: number): void {
    if (!this.eventsEnabled) return;
    // A change gives the rocket a new modification id, which voids the configuration's cached bounds.
    this.config.invalidateBounds();
    for (const c of [...this.iterate(true)]) c.componentChanged(type);
  }
}

/** ExternalComponent.Finish roughness sizes, m, by the app's finish names. */
export const FINISH_ROUGHNESS: Readonly<Record<string, number>> = {
  rough: 500.0e-6,
  roughunfinished: 250.0e-6,
  unfinished: 150.0e-6,
  normal: 60.0e-6,
  regular: 60.0e-6,
  smooth: 20.0e-6,
  optimum: 5.0e-6,
  polished: 2.0e-6,
  finishpolished: 0.5e-6,
  mirror: 0.0e-6,
};

export abstract class ExternalComponent extends RocketComponent {
  protected material: Material = DEFAULT_BULK;
  /** m: the surface finish's roughness; regular paint by default. */
  roughness = FINISH_ROUGHNESS["normal"]!;

  getMaterial(): Material {
    return this.material;
  }

  setMaterial(mat: Material): void {
    if (mat.type !== "bulk")
      throw new Error(
        `ExternalComponent requires a bulk material type=${mat.type}`,
      );
    if (this.material.equals(mat)) return;
    this.material = mat;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  abstract getComponentVolume(): number;

  getComponentMass(): number {
    return this.material.density * this.getComponentVolume();
  }

  isMassive(): boolean {
    return true;
  }

  override isExternalComponent(): boolean {
    return true;
  }

  override isAerodynamic(): boolean {
    return true;
  }
}

export abstract class InternalComponent extends RocketComponent {
  constructor() {
    super("bottom");
  }

  override setAxialMethod(method: AxialMethod): void {
    super.setAxialMethod(method);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  isMassive(): boolean {
    return true;
  }

  override isInternalComponent(): boolean {
    return true;
  }
}

export abstract class StructuralComponent extends InternalComponent {
  private material: Material = DEFAULT_BULK;

  getMaterial(): Material {
    return this.material;
  }

  setMaterial(mat: Material): void {
    if (mat.type !== "bulk")
      throw new Error(`Attempted to set non-bulk material ${mat.name}`);
    if (mat.equals(this.material)) return;
    this.material = mat;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }
}

/** A component that can carry a motor (MotorMount): BodyTube and InnerTube. */
export interface MotorMount extends RocketComponent {
  readonly isMotorMountKind: true;
  motorConfig: MotorConfig | null;
  /** setMotorConfig: a loaded motor makes the part a mount, with no change event. */
  setMotorConfig(config: MotorConfig): void;
  isMotorMount(): boolean;
  setMotorMount(active: boolean): void;
  getMotorOverhang(): number;
  setMotorOverhang(overhang: number): void;
}

export const isMotorMount = (c: RocketComponent): c is MotorMount =>
  (c as Partial<MotorMount>).isMotorMountKind === true;

/** A parent whose inner radius automatic rings and mass objects size against (RadialParent). */
export interface RadialParent {
  getInnerRadiusAt(x: number): number;
}

export const isRadialParent = (
  c: RocketComponent | null,
): c is RocketComponent & RadialParent =>
  c !== null &&
  typeof (c as Partial<RadialParent>).getInnerRadiusAt === "function";
