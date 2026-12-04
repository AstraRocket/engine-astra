// The once-per-design half of OpenRocket's Barrowman calculators: what the *Calc constructors precompute
// (SymmetricComponentCalc, FinSetCalc with its NACA 1307 model, TubeFinSetCalc) and the geometry warnings they hold.
// The terms that depend on Mach and angle of attack are the kernel's (engine-astra/kernel/src/aero). Each part's getters
// are read in the constructor's order, because a read can settle an automatic radius.
import { BodyTube, SymmetricComponent, Transition } from '../mass/body';
import { ComponentAssembly, type RocketComponent } from '../mass/component';
import { LaunchLug, RailButton } from '../mass/external';
import { FinSet, TrapezoidFinSet, TubeFinSet } from '../mass/finSet';
import { EPSILON, clamp, equals, hypot, pow2 } from '../mass/math';
import {
  AIRFOIL_BICONVEX,
  AIRFOIL_DOUBLEWEDGE,
  AIRFOIL_HEXAGONAL,
  AIRFOIL_HEXBLUNTBASE,
  AIRFOIL_NACA,
  AIRFOIL_NONE,
  AIRFOIL_SINGLEWEDGE,
  CROSS_AIRFOIL,
  CROSS_ROUNDED,
  CROSS_SQUARE,
  NOSE_CONICAL,
  NOSE_NONE,
  NOSE_OTHER,
  SHAPE_CONICAL,
  SHAPE_ELLIPSOID,
  SHAPE_HAACK,
  SHAPE_NONE,
  SHAPE_OGIVE,
  SHAPE_PARABOLIC,
  SHAPE_POWER,
} from '../layout.generated';
import { WarningSet } from './warnings';

/** BodyAero's fields from SymmetricComponentCalc: its constructor and its lazily cached CNa and CP. */
export interface BodyGeometry {
  isTube: number;
  noseShape: number;
  shape: number;
  cna: number;
  cp: number;
  planformArea: number;
  planformCenter: number;
  length: number;
  foreRadius: number;
  aftRadius: number;
  fineness: number;
  shapeParameter: number;
  sinphi: number;
  frontalArea: number;
  wetArea: number;
}

/** FinAero's fields, but the pool offset, and the chord lengths that go in the pool. */
export interface FinGeometry {
  interferenceFinCount: number;
  hasNaca: number;
  crossSection: number;
  airfoil: number;
  rectangular: number;
  cosGammaLead: number;
  thickness: number;
  rollSum: number;
  cantAngle: number;
  airfoilLeDiamond: number;
  airfoilTeDiamond: number;
  finLeRadius: number;
  chordLengths: number[];
  finArea: number;
  span: number;
  macSpan: number;
  macLead: number;
  macLength: number;
  cosGamma: number;
  aspectRatio: number;
  bodyRadius: number;
  afterbodyFactor: number;
  rootLead: number;
  rootTrail: number;
  nacaRootChord: number;
  nacaTipChord: number;
  nacaSweep: number;
  nacaBodyEnd: number;
}

/** TubeFinAero's fields. */
export interface TubeFinGeometry {
  outerRadius: number;
  chord: number;
  aspectRatio: number;
  cna: number;
  bodyRadius: number;
  innerDiameter: number;
  innerArea: number;
  frontalArea: number;
  intersticeArea: number;
  wettedArea: number;
}

/** LugAero's fields: TubeCalc's constructor. */
export interface LugGeometry {
  length: number;
  innerDiameter: number;
  innerArea: number;
  frontalArea: number;
}

/** ButtonAero's fields but the pool offset, and each button's station from the nose tip. */
export interface ButtonGeometry {
  instanceCount: number;
  totalHeight: number;
  outerDiameter: number;
  innerDiameter: number;
  innerHeight: number;
  positions: number[];
}

export type PartGeometry =
  | { kind: 'body'; values: BodyGeometry }
  | { kind: 'fin'; values: FinGeometry; warnings: WarningSet; parallelFins: boolean }
  | { kind: 'tubeFin'; values: TubeFinGeometry; warnings: WarningSet }
  | { kind: 'lug'; values: LugGeometry }
  | { kind: 'button'; values: ButtonGeometry }
  | { kind: 'assembly' };

const SHAPE_KINDS: Readonly<Record<string, number>> = {
  conical: SHAPE_CONICAL,
  ogive: SHAPE_OGIVE,
  ellipsoid: SHAPE_ELLIPSOID,
  power: SHAPE_POWER,
  parabolic: SHAPE_PARABOLIC,
  haack: SHAPE_HAACK,
};

const CROSS_SECTIONS: Readonly<Record<string, number>> = {
  square: CROSS_SQUARE,
  rounded: CROSS_ROUNDED,
  airfoil: CROSS_AIRFOIL,
};

const AIRFOIL_SECTIONS: Readonly<Record<string, number>> = {
  hexagonal: AIRFOIL_HEXAGONAL,
  naca: AIRFOIL_NACA,
  doublewedge: AIRFOIL_DOUBLEWEDGE,
  biconvex: AIRFOIL_BICONVEX,
  hexbluntbase: AIRFOIL_HEXBLUNTBASE,
  singlewedge: AIRFOIL_SINGLEWEDGE,
};

/** SymmetricComponentCalc's constructor and the first-call cache of calculateNonaxialForces. */
function bodyGeometry(c: SymmetricComponent): BodyGeometry {
  const length = c.getLength();
  let foreRadius: number;
  let aftRadius: number;
  if (length > 0) {
    foreRadius = c.getForeRadius();
    aftRadius = c.getAftRadius();
  } else {
    // A zero-length part is a disk: both ends take the larger radius.
    foreRadius = aftRadius = Math.max(c.getForeRadius(), c.getAftRadius());
  }
  const fineness = length / (2 * Math.abs(aftRadius - foreRadius));
  const fullVolume = c.getFullVolume();
  const planformArea = c.getComponentPlanformArea();
  const planformCenter = c.getComponentPlanformCenter();
  const wetArea = c.getComponentWetArea();
  const isNose = c.getForeRadius() < 1e-9 && c.getAftRadius() > c.getForeRadius();
  let noseShape = NOSE_NONE;
  if (isNose) noseShape = c instanceof Transition && c.getShapeType().key === 'conical' ? NOSE_CONICAL : NOSE_OTHER;
  let shape = SHAPE_NONE;
  let shapeParameter = 0;
  let frontalArea = 0;
  let sinphi = 0;
  if (c instanceof Transition) {
    shape = SHAPE_KINDS[c.getShapeType().key]!;
    shapeParameter = c.getShapeParameter();
    frontalArea = Math.abs(Math.PI * (foreRadius * foreRadius - aftRadius * aftRadius));
    const r = c.getRadiusAt(0.99 * length);
    if (shape === SHAPE_OGIVE && shapeParameter === 1.0) sinphi = 0;
    else sinphi = (aftRadius - r) / hypot(aftRadius - r, 0.01 * length);
  } else if (!(c instanceof BodyTube)) {
    throw new Error(`Unknown component type ${c.getComponentName()}`);
  }
  const common = {
    noseShape,
    shape,
    planformArea,
    planformCenter,
    length,
    foreRadius,
    aftRadius,
    fineness,
    shapeParameter,
    sinphi,
    frontalArea,
    wetArea,
  };
  if (equals(foreRadius, aftRadius)) return { ...common, isTube: 1, cna: 0, cp: Number.NaN };
  const a0 = Math.PI * pow2(foreRadius);
  const a1 = Math.PI * pow2(aftRadius);
  return { ...common, isTube: 0, cna: 2 * (a1 - a0), cp: (length * a1 - fullVolume) / (a1 - a0) };
}

/** FinSetCalc.DIVISIONS. */
const DIVISIONS = 48;

/** Java's (int) cast of a double: toward zero, NaN to 0, saturating. */
function javaInt(x: number): number {
  if (Number.isNaN(x)) return 0;
  return Math.max(-2147483648, Math.min(2147483647, Math.trunc(x)));
}

const clampInt = (x: number, min: number, max: number): number => (x < min ? min : x > max ? max : x);

interface Chords {
  macLength: number;
  macSpan: number;
  macLead: number;
  cosGamma: number;
  cosGammaLead: number;
  rollSum: number;
  rootLead: number;
  rootTrail: number;
  chordLengths: number[];
}

/** calculateFinGeometry: the warnings, and the MAC and sweep from the chords at DIVISIONS stations. */
function finChords(fins: FinSet, span: number, warnings: WarningSet, thickness: number, bodyRadius: number): Chords {
  let points = fins.getFinPoints();
  let down = false;
  for (let i = 1; i < points.length; i++) {
    if (points[i]!.y > points[i - 1]!.y + 0.001 && down) {
      warnings.add('JAGGED_EDGED_FIN', fins);
      break;
    }
    if (points[i]!.y < points[i - 1]!.y - 0.001) down = true;
  }
  if (bodyRadius > 0 && thickness > bodyRadius / 2) warnings.add('THICK_FIN', fins);

  points = fins.getFinPointsWithRoot();
  const chordLead = new Array<number>(DIVISIONS).fill(Number.POSITIVE_INFINITY);
  const chordTrail = new Array<number>(DIVISIONS).fill(Number.NEGATIVE_INFINITY);
  const chordLength = new Array<number>(DIVISIONS).fill(0);
  for (let point = 1; point < points.length; point++) {
    const x1 = points[point - 1]!.x;
    const y1 = points[point - 1]!.y;
    const x2 = points[point]!.x;
    const y2 = points[point]!.y;
    if (equals(y1, y2, 0.001)) continue;
    let i1 = javaInt(((y1 * 1.0001) / span) * (DIVISIONS - 1));
    let i2 = javaInt(((y2 * 1.0001) / span) * (DIVISIONS - 1));
    i1 = clampInt(i1, 0, DIVISIONS - 1);
    i2 = clampInt(i2, 0, DIVISIONS - 1);
    if (i1 > i2) [i1, i2] = [i2, i1];
    for (let i = i1; i <= i2; i++) {
      const y = (i * span) / (DIVISIONS - 1);
      const x = clamp(((y - y2) / (y1 - y2)) * x1 + ((y1 - y) / (y1 - y2)) * x2, Math.min(x1, x2), Math.max(x1, x2));
      if (x < chordLead[i]!) chordLead[i] = x;
      if (x > chordTrail[i]!) chordTrail[i] = x;
      if (y1 < y2) chordLength[i]! -= x;
      else chordLength[i]! += x;
    }
  }
  for (let i = 0; i < DIVISIONS; i++) {
    if (!Number.isFinite(chordLead[i]!) || !Number.isFinite(chordTrail[i]!)) {
      chordLead[i] = 0;
      chordTrail[i] = 0;
    }
    if (chordLength[i]! < 0 || Number.isNaN(chordLength[i]!)) chordLength[i] = 0;
    if (chordLength[i]! > chordTrail[i]! - chordLead[i]!) chordLength[i] = chordTrail[i]! - chordLead[i]!;
  }

  let macLength = 0;
  let macLead = 0;
  let macSpan = 0;
  let cosGamma = 0;
  let cosGammaLead = 0;
  let rollSum = 0;
  let area = 0;
  const radius = fins.getFinFront().y;
  const dy = span / (DIVISIONS - 1);
  for (let i = 0; i < DIVISIONS; i++) {
    const length = chordTrail[i]! - chordLead[i]!;
    const y = i * dy;
    macLength += length * length;
    macSpan += y * length;
    macLead += chordLead[i]! * length;
    area += length;
    rollSum += chordLength[i]! * pow2(radius + y);
    if (i > 0) {
      let dx = (chordTrail[i]! + chordLead[i]!) / 2 - (chordTrail[i - 1]! + chordLead[i - 1]!) / 2;
      let h = hypot(dx, dy);
      if (h !== 0) cosGamma += dy / h;
      dx = chordLead[i]! - chordLead[i - 1]!;
      h = hypot(dx, dy);
      if (h !== 0) cosGammaLead += dy / h;
    }
  }
  macLength *= dy;
  macSpan *= dy;
  macLead *= dy;
  area *= dy;
  rollSum *= dy;
  if (area > EPSILON) {
    macLength /= area;
    macSpan /= area;
    macLead /= area;
  } else {
    macLength = 0;
    macSpan = 0;
    macLead = 0;
  }
  cosGamma /= DIVISIONS - 1;
  cosGammaLead /= DIVISIONS - 1;
  return {
    macLength,
    macSpan,
    macLead,
    cosGamma,
    cosGammaLead,
    rollSum,
    rootLead: chordLead[0]!,
    rootTrail: chordTrail[0]!,
    chordLengths: chordLength,
  };
}

/** calculateInterferenceFinCount: fins on the same parent whose roots overlap this set's. */
function interferenceFinCount(fins: FinSet): number {
  const parent = fins.parent;
  if (parent === null) throw new Error('fin set without parent component');
  const lead = fins.toRelativeX(0, parent);
  const trail = fins.toRelativeX(fins.getLength(), parent);
  let count: number;
  if (trail - lead < 0.007) {
    count = fins.getFinCount();
  } else {
    count = 0;
    for (const c of parent.children) {
      if (!(c instanceof FinSet)) continue;
      const finLead = c.toRelativeX(0, parent);
      const finTrail = c.toRelativeX(c.getLength(), parent);
      if (finLead < trail - 0.005 && finTrail > lead + 0.005) count += c.getFinCount();
    }
  }
  if (count < fins.getFinCount()) {
    throw new Error(`Counted ${count} parallel fins, when component itself has ${fins.getFinCount()}`);
  }
  return count;
}

/** calculateAfterbodyFactor: body behind the trailing edge, in root chords, for the NACA 1307 carryover weight. */
function afterbodyFactor(fins: FinSet): number {
  const rootChord = fins.getLength();
  const parent = fins.parent;
  if (parent === null || !(rootChord > EPSILON)) return 1.0;
  const finTopInParent = fins.getAxialOffsetAs('top');
  let afterLen = Math.max(0, parent.getLength() - (finTopInParent + rootChord));
  const grand = parent.parent;
  if (grand !== null) {
    let after = false;
    for (const c of grand.children) {
      if (c === parent) {
        after = true;
        continue;
      }
      if (after && c instanceof SymmetricComponent) afterLen += c.getLength();
    }
  }
  return Math.min(1.0, 0.5 + afterLen / rootChord);
}

/** calculateCylindricalAfterbodyEnd: flush, equal-radius body tubes in the same assembly count as one cylinder. */
function cylindricalAfterbodyEnd(fins: FinSet, bodyTube: BodyTube): number {
  const finFront = fins.getAxialOffsetAs('absolute');
  const cylinderRadius = bodyTube.getAftRadius();
  let bodyEnd = bodyTube.getAxialOffsetAs('absolute') + bodyTube.getLength();
  let currentTube = bodyTube;
  for (;;) {
    const candidate = currentTube.getNextSymmetricComponent();
    if (!(candidate instanceof BodyTube) || candidate.parent !== bodyTube.parent) break;
    const nextStart = candidate.getAxialOffsetAs('absolute');
    if (
      !equals(bodyEnd, nextStart) ||
      !equals(candidate.getForeRadius(), cylinderRadius) ||
      !equals(candidate.getAftRadius(), cylinderRadius)
    ) {
      break;
    }
    bodyEnd = nextStart + candidate.getLength();
    currentTube = candidate;
  }
  return bodyEnd - finFront;
}

const NACA_EDGE_EPSILON = 1.0e-6;
const NACA_MAX_RADIUS_SEMISPAN_RATIO = 0.6;

/** NACA1307FinBodyInterference.isApplicable: a trapezoid the charts cover, on enough constant-radius body. */
function nacaApplicable(
  bodyRadius: number,
  span: number,
  rootChord: number,
  tipChord: number,
  sweep: number,
  aspectRatio: number,
  bodyEnd: number,
): boolean {
  if (
    !(bodyRadius > EPSILON) ||
    !(span > EPSILON) ||
    !(rootChord > EPSILON) ||
    tipChord < 0 ||
    tipChord > rootChord ||
    !(aspectRatio > EPSILON) ||
    Number.isNaN(bodyEnd) ||
    bodyEnd + NACA_EDGE_EPSILON < rootChord
  ) {
    return false;
  }
  const radiusSemispanRatio = bodyRadius / (bodyRadius + span);
  const trailingEdgeSweep = sweep + tipChord - rootChord;
  const taperRatio = tipChord / rootChord;
  const maximumSweep = rootChord - tipChord;
  const leadingEdgeFraction = maximumSweep <= NACA_EDGE_EPSILON ? 0.0 : clamp(sweep / maximumSweep, 0.0, 1.0);
  const requiresMissingChartFifteenPanel =
    taperRatio < 0.5 - NACA_EDGE_EPSILON && leadingEdgeFraction < 0.5 - NACA_EDGE_EPSILON;
  return (
    radiusSemispanRatio <= NACA_MAX_RADIUS_SEMISPAN_RATIO + NACA_EDGE_EPSILON &&
    sweep >= -NACA_EDGE_EPSILON &&
    trailingEdgeSweep <= NACA_EDGE_EPSILON &&
    !requiresMissingChartFifteenPanel
  );
}

/** FinSetCalc's constructor. */
function finGeometry(fins: FinSet): PartGeometry {
  const warnings = new WarningSet();
  const thickness = fins.getThickness();
  const bodyRadius = fins.getBodyRadius();
  fins.getFinCount();
  const cantAngle = fins.getCantAngle();
  fins.getSpan();
  fins.getPlanformArea();
  const crossSection = CROSS_SECTIONS[fins.getCrossSection()]!;
  const rectangular = fins instanceof TrapezoidFinSet && equals(fins.getRootChord(), fins.getTipChord()) ? 1 : 0;
  const section = fins.getAirfoilSection();
  const airfoil = section === null ? AIRFOIL_NONE : AIRFOIL_SECTIONS[section]!;
  // calculateFinGeometry
  const span = fins.getSpan();
  const finArea = fins.getPlanformArea();
  let aspectRatio: number;
  if (finArea < EPSILON) {
    warnings.add('ZERO_AREA_FIN', fins);
    aspectRatio = 0;
  } else {
    aspectRatio = (2 * pow2(span)) / finArea;
  }
  const chords = finChords(fins, span, warnings, thickness, bodyRadius);
  const interference = interferenceFinCount(fins);
  const afterbody = afterbodyFactor(fins);

  // createBodyFinInterferenceModel
  let naca = { has: 0, rootChord: 0, tipChord: 0, sweep: 0, bodyEnd: 0 };
  if (fins instanceof TrapezoidFinSet && fins.parent instanceof BodyTube) {
    const finFront = fins.getAxialFront();
    if (finFront >= -EPSILON) {
      const bodyEnd = cylindricalAfterbodyEnd(fins, fins.parent);
      const rootChord = fins.getRootChord();
      const tipChord = fins.getTipChord();
      const sweep = fins.getSweep();
      if (nacaApplicable(bodyRadius, span, rootChord, tipChord, sweep, aspectRatio, bodyEnd)) {
        naca = { has: 1, rootChord, tipChord, sweep, bodyEnd };
      }
    }
  }
  return {
    kind: 'fin',
    warnings,
    // The interference switch's default branch, which also scales CNa by 0.75 in the kernel.
    parallelFins: interference < 1 || interference > 8,
    values: {
      interferenceFinCount: interference,
      hasNaca: naca.has,
      crossSection,
      airfoil,
      rectangular,
      cosGammaLead: chords.cosGammaLead,
      thickness,
      rollSum: chords.rollSum,
      cantAngle,
      airfoilLeDiamond: fins.getAirfoilLeDiamond(),
      airfoilTeDiamond: fins.getAirfoilTeDiamond(),
      finLeRadius: fins.getFinLeRadius(),
      chordLengths: chords.chordLengths,
      finArea,
      span,
      macSpan: chords.macSpan,
      macLead: chords.macLead,
      macLength: chords.macLength,
      cosGamma: chords.cosGamma,
      aspectRatio,
      bodyRadius,
      afterbodyFactor: afterbody,
      rootLead: chords.rootLead,
      rootTrail: chords.rootTrail,
      nacaRootChord: naca.rootChord,
      nacaTipChord: naca.tipChord,
      nacaSweep: naca.sweep,
      nacaBodyEnd: naca.bodyEnd,
    },
  };
}

/** TubeCalc's and TubeFinSetCalc's constructors. */
function tubeFinGeometry(tubes: TubeFinSet): PartGeometry {
  const tube = lugGeometryOf(tubes.getLength(), tubes.getInnerRadius(), tubes.getOuterRadius());
  const warnings = new WarningSet();
  if (tubes.getFinCount() === 1) warnings.add('TUBE_ISOLATED', tubes);
  else if (tubes.getTubeSeparation() > EPSILON) warnings.add('TUBE_SEPARATION', tubes);
  else if (tubes.getTubeSeparation() < -EPSILON) warnings.add('TUBE_OVERLAP', tubes);
  const bodyRadius = tubes.getBodyRadius();
  const chord = tubes.getLength();
  const innerRadius = tubes.getInnerRadius();
  const outerRadius = tubes.getOuterRadius();
  const aspectRatio = (2 * innerRadius) / chord;
  // The interstice between tube and body, and the wetted area, from the tangent triangle.
  const d = Math.sqrt(pow2(bodyRadius + outerRadius) - pow2(outerRadius));
  const a = d * outerRadius;
  const theta1 = Math.acos(outerRadius / (outerRadius + bodyRadius));
  const a1 = pow2(outerRadius) * theta1;
  const theta2 = Math.PI / 2.0 - theta1;
  const a2 = pow2(bodyRadius) * theta2;
  const intersticeArea = a - a1 - a2;
  const outerArea = chord * 2.0 * (Math.PI - theta1) * outerRadius;
  const maskedArea = chord * 2.0 * theta2 * bodyRadius;
  const wettedArea = outerArea - maskedArea;
  const arPrime = (2 * aspectRatio) / Math.PI;
  const cna = 2 * (arPrime / (1 + arPrime)) * Math.PI * Math.PI * innerRadius * chord;
  return {
    kind: 'tubeFin',
    warnings,
    values: {
      outerRadius,
      chord,
      aspectRatio,
      cna,
      bodyRadius,
      innerDiameter: tube.innerDiameter,
      innerArea: tube.innerArea,
      frontalArea: tube.frontalArea,
      intersticeArea,
      wettedArea,
    },
  };
}

/** TubeCalc's constructor: the bore and the frontal ring. */
function lugGeometryOf(length: number, innerRadius: number, outerRadius: number): LugGeometry {
  const innerDiameter = 2 * innerRadius;
  const innerArea = Math.PI * pow2(innerRadius);
  const totalArea = Math.PI * pow2(outerRadius);
  return { length, innerDiameter, innerArea, frontalArea: totalArea - innerArea };
}

/** RailButtonCalc's inputs, each button's station measured as toAbsolute does. */
function buttonGeometry(b: RailButton): ButtonGeometry {
  const instanceCount = b.getInstanceCount();
  const offsets = b.getInstanceOffsets();
  const positions: number[] = [];
  for (let i = 0; i < instanceCount; i++) positions.push(b.getLocationX() + offsets[i]!.x);
  return {
    instanceCount,
    totalHeight: b.getTotalHeight(),
    outerDiameter: b.getOuterDiameter(),
    innerDiameter: b.getInnerDiameter(),
    innerHeight: b.getInnerHeight(),
    positions,
  };
}

/**
 * The calculation object createCalcObject builds for one part, with what its constructor reads. Launch lugs, rail
 * buttons and assemblies add no normal force; lugs and buttons carry their drag geometry.
 */
export function partGeometry(c: RocketComponent): PartGeometry {
  if (c instanceof FinSet) return finGeometry(c);
  if (c instanceof TubeFinSet) return tubeFinGeometry(c);
  if (c instanceof SymmetricComponent) return { kind: 'body', values: bodyGeometry(c) };
  if (c instanceof LaunchLug) {
    return { kind: 'lug', values: lugGeometryOf(c.getLength(), c.getInnerRadius(), c.getOuterRadius()) };
  }
  if (c instanceof RailButton) return { kind: 'button', values: buttonGeometry(c) };
  if (c instanceof ComponentAssembly) return { kind: 'assembly' };
  throw new Error(`No aerodynamic calculator for component: ${c.getComponentName()}`);
}
