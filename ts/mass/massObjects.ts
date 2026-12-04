// OpenRocket's MassObject family (rocketcomponent/MassObject, MassComponent, RecoveryDevice, Parachute, Streamer,
// ShockCord).
// An automatic radius keeps the packed volume and stretches the length to match, but only when getRadius() runs:
// getLength() divides by whatever radius was last stored, so the order of reads is part of the result.
import {
  AERODYNAMIC_CHANGE,
  BOTH_CHANGE,
  DEFAULT_LINE,
  DEFAULT_SURFACE,
  defaultName,
  InternalComponent,
  MASS_CHANGE,
  Rocket,
  type Material,
  type RocketComponent,
} from './component';
import { BodyTube, NoseCone, Transition } from './body';
import { RingComponent } from './rings';
import { Coord, equals, mmax, mmin, pow2, reducePi } from './math';

export abstract class MassObject extends InternalComponent {
  protected radius = 0;
  private autoRadius = false;
  /** The packed volume, without the factor pi. */
  private volume = 0;
  private radialPosition = 0;
  private radialDirection = 0;
  private shiftY = 0;
  private shiftZ = 0;

  constructor(length = 0.025, radius = 0.0125) {
    super();
    this.length = length;
    this.radius = radius;
    this.updateVolume(radius);
    this.setAxialMethod('top');
    this.setAxialOffset(0.0);
  }

  override isAfter(): boolean {
    return false;
  }

  private updateVolume(radius: number): void {
    this.volume = Math.pow(radius, 2) * this.length;
  }

  override getLength(): number {
    if (this.autoRadius) this.length = this.getAutoLength();
    return this.length;
  }

  setLength(length: number): void {
    length = Math.max(length, 0);
    if (equals(this.length, length)) return;
    this.length = length;
    this.updateVolume(this.autoRadius ? this.getAutoRadius() : this.radius);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  private getAutoLength(): number {
    if (equals(this.radius, 0)) return this.length;
    return this.volume / Math.pow(this.radius, 2);
  }

  getRadius(): number {
    if (this.autoRadius) {
      this.radius = this.getAutoRadius();
      this.length = this.getAutoLength();
    }
    return this.radius;
  }

  getAutoRadius(): number {
    if (this.parent === null) return this.radius;
    const autoRadius = this.getMaxParentRadius();
    return equals(autoRadius, 0) ? this.radius : autoRadius;
  }

  getMaxParentRadius(): number {
    const parent = this.parent;
    if (parent instanceof NoseCone) return parent.getBaseRadius();
    if (parent instanceof Transition) return Math.max(parent.getForeRadius(), parent.getAftRadius());
    if (parent instanceof BodyTube) return parent.getInnerRadius();
    if (parent instanceof RingComponent) return parent.getInnerRadius();
    return 0;
  }

  setRadius(radius: number): void {
    radius = Math.max(radius, 0);
    if (equals(this.radius, radius) && !this.autoRadius) return;
    this.autoRadius = false;
    this.radius = radius;
    this.updateVolume(radius);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  isRadiusAutomatic(): boolean {
    return this.autoRadius;
  }

  setRadiusAutomatic(auto: boolean): void {
    if (this.autoRadius === auto) return;
    this.autoRadius = auto;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setRadialPosition(radialPosition: number): void {
    radialPosition = Math.max(radialPosition, 0);
    if (equals(this.radialPosition, radialPosition)) return;
    this.radialPosition = radialPosition;
    this.shiftY = radialPosition * Math.cos(this.radialDirection);
    this.shiftZ = radialPosition * Math.sin(this.radialDirection);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setRadialDirection(radialDirection: number): void {
    radialDirection = reducePi(radialDirection);
    if (equals(this.radialDirection, radialDirection)) return;
    this.radialDirection = radialDirection;
    this.shiftY = this.radialPosition * Math.cos(radialDirection);
    this.shiftZ = this.radialPosition * Math.sin(radialDirection);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getComponentCG(): Coord {
    const x = this.getLength() / 2;
    return new Coord(x, this.shiftY, this.shiftZ, this.getComponentMass());
  }

  /** Reads getRadius(), which settles an automatic radius and the length that follows it. */
  getLongitudinalUnitInertia(): number {
    return (3 * pow2(this.getRadius()) + pow2(this.getLength())) / 12;
  }

  getRotationalUnitInertia(): number {
    return pow2(this.getRadius()) / 2;
  }

  /** Not BoxBounded: getComponentBounds, in the part's own frame (which the bounds walk never transforms). */
  override legacyBoundsX(): readonly [number, number] {
    this.getRadius();
    const length = this.getLength();
    this.getRadius();
    return [Math.min(0, length), Math.max(0, length)];
  }

  /** What a read can change: the stored radius and length. */
  readState(): readonly [number, number] {
    return [this.radius, this.length];
  }

  /** Puts back what readState returned, as a copy's reads leave the original. */
  restoreState([radius, length]: readonly [number, number]): void {
    this.radius = radius;
    this.length = length;
  }
}

export class MassComponent extends MassObject {
  private mass = 0;

  getComponentName(): string {
    return defaultName('MassComponent.MassComponent');
  }

  isCompatible(c: RocketComponent): boolean {
    return c.isInternalComponent();
  }

  getComponentMass(): number {
    return this.mass;
  }

  setComponentMass(mass: number): void {
    mass = Math.max(mass, 0);
    if (equals(this.mass, mass)) return;
    this.mass = mass;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }
}

/** Parachute.DEFAULT_CD, every recovery device's starting Cd. */
const DEFAULT_CD = 0.8;

/** DeploymentConfiguration.DeployEvent, by the factory's lowercase key. */
export type DeployEvent = 'launch' | 'ejection' | 'apogee' | 'altitude' | 'lowerstageseparation' | 'never';

export abstract class RecoveryDevice extends MassObject {
  private material: Material = DEFAULT_SURFACE;
  protected cd = DEFAULT_CD;
  protected cdAutomatic = true;
  /** The default DeploymentConfiguration: deploy on the ejection charge, at once, 200 m being the altitude's. */
  deployEvent: DeployEvent = 'ejection';
  deployAltitude = 200;
  deployDelay = 0;
  /** RecoveryDevice.isDrogue: what the recovery warnings read. */
  drogue = false;

  /** DeploymentConfiguration.setDeployAltitude: a value within MathUtil.equals of the current one is not taken. */
  setDeployAltitude(altitude: number): void {
    if (equals(this.deployAltitude, altitude)) return;
    this.deployAltitude = altitude;
  }

  /** DeploymentConfiguration.setDeployDelay. */
  setDeployDelay(delay: number): void {
    if (equals(this.deployDelay, delay)) return;
    this.deployDelay = delay;
  }

  abstract getArea(): number;
  /** getComponentCD(mach): the automatic Cd. */
  abstract getComponentCD(mach: number): number;

  /** getCD(): at Mach 0, an automatic Cd is recomputed and stored. */
  getCD(): number {
    if (this.cdAutomatic) this.cd = this.getComponentCD(0);
    return this.cd;
  }

  setCD(cd: number): void {
    if (equals(this.cd, cd) && !this.cdAutomatic) return;
    this.cd = cd;
    this.cdAutomatic = false;
    this.fireComponentChangeEvent(AERODYNAMIC_CHANGE);
  }

  setCDAutomatic(auto: boolean): void {
    if (this.cdAutomatic === auto) return;
    this.cdAutomatic = auto;
    this.fireComponentChangeEvent(AERODYNAMIC_CHANGE);
  }

  getMaterial(): Material {
    return this.material;
  }

  setMaterial(mat: Material): void {
    if (mat.type !== 'surface') throw new Error(`Attempted to set non-surface material ${mat.name}`);
    if (mat.equals(this.material)) return;
    this.material = mat;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getComponentMass(): number {
    return this.getArea() * this.getMaterial().density;
  }
}

/** ShockCord.AUTO_CORD_LENGTH_RATIO. */
const AUTO_CORD_LENGTH_RATIO = 3.0;

/** Parachute.AUTO_LINE_LENGTH_RATIO. */
const AUTO_LINE_LENGTH_RATIO = 1.5;

export class Parachute extends RecoveryDevice {
  private diameter = 0.3;
  private lineMaterial: Material = DEFAULT_LINE;
  private lineCount = 6;
  private lineLength = 0.3;
  private lineLengthAutomatic = true;

  getComponentName(): string {
    return defaultName('Parachute.Parachute');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  setDiameter(d: number): void {
    if (equals(this.diameter, d)) return;
    this.diameter = d;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getArea(): number {
    return Math.PI * pow2(this.diameter / 2);
  }

  /** A parachute has no Cd estimate of its own: the automatic Cd is the stored one. */
  getComponentCD(_mach: number): number {
    return this.cd;
  }

  getLineCount(): number {
    return this.lineCount;
  }

  setLineCount(n: number): void {
    if (this.lineCount === n) return;
    this.lineCount = n;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getLineLength(): number {
    if (this.lineLengthAutomatic) this.lineLength = this.diameter * AUTO_LINE_LENGTH_RATIO;
    return this.lineLength;
  }

  setLineLength(length: number): void {
    if (equals(this.lineLength, length) && !this.lineLengthAutomatic) return;
    this.lineLength = length;
    this.lineLengthAutomatic = false;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setLineLengthAutomatic(auto: boolean): void {
    if (this.lineLengthAutomatic === auto) return;
    this.lineLengthAutomatic = auto;
    if (this.lineLengthAutomatic) this.lineLength = this.diameter * AUTO_LINE_LENGTH_RATIO;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setLineMaterial(mat: Material): void {
    if (mat.type !== 'line') throw new Error(`Attempted to set non-line material ${mat.name}`);
    if (mat.equals(this.lineMaterial)) return;
    this.lineMaterial = mat;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  override getComponentMass(): number {
    return super.getComponentMass() + this.getLineCount() * this.getLineLength() * this.lineMaterial.density;
  }
}

export class ShockCord extends MassObject {
  private material: Material = DEFAULT_LINE;
  private cordLength = 0.4;
  private cordLengthAutomatic = true;

  getComponentName(): string {
    return defaultName('ShockCord.ShockCord');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  setMaterial(m: Material): void {
    if (m.type !== 'line') throw new Error('Attempting to set non-linear material.');
    if (this.material.equals(m)) return;
    this.material = m;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  /** An automatic cord is three rocket lengths (the selected configuration's bounding length). */
  getCordLength(): number {
    if (this.cordLengthAutomatic) this.cordLength = this.getAutoCordLength();
    return this.cordLength;
  }

  private getAutoCordLength(): number {
    const root = this.getRoot();
    if (!(root instanceof Rocket)) return this.cordLength;
    return root.getLength() * AUTO_CORD_LENGTH_RATIO;
  }

  setCordLengthAutomatic(auto: boolean): void {
    if (this.cordLengthAutomatic === auto) return;
    this.cordLengthAutomatic = auto;
    if (this.cordLengthAutomatic) this.cordLength = this.getAutoCordLength();
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setCordLength(length: number): void {
    length = mmax(length, 0);
    if (equals(length, this.cordLength) && !this.cordLengthAutomatic) return;
    this.cordLength = length;
    this.cordLengthAutomatic = false;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getComponentMass(): number {
    return this.material.density * this.getCordLength();
  }
}

export class Streamer extends RecoveryDevice {
  private stripLength = 0.5;
  private stripWidth = 0.05;

  getComponentName(): string {
    return defaultName('Streamer.Streamer');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  setStripLength(stripLength: number): void {
    if (equals(this.stripLength, stripLength)) return;
    this.stripLength = stripLength;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setStripWidth(stripWidth: number): void {
    if (equals(this.stripWidth, stripWidth)) return;
    this.stripWidth = stripWidth;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getArea(): number {
    return this.stripWidth * this.stripLength;
  }

  /** Streamer.getComponentCD: from the material's surface density and the strip length, capped at 0.4. */
  getComponentCD(_mach: number): number {
    const density = this.getMaterial().density;
    let cd = (0.034 * ((density + 0.025) / 0.105) * (this.stripLength + 1)) / this.stripLength;
    cd = mmin(cd, 0.4);
    return cd;
  }
}
