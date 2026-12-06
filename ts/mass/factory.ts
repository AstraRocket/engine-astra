// The facade's tree builder (engine-java/src/api/java/api/ComponentFactory.java and OpenRocketEngine.buildRocket):
// the same defaults, the same setter order and the same post-attach passes, because OpenRocket's setters clamp
// against whatever the part's neighbors say at the moment each one runs.
import type { RocketTree } from '../../../web/src/engine/types';
import { CD_BODY_RATIO, CD_BODY_SCALED } from '../layout.generated';
import {
  AxialStage,
  ExternalComponent,
  FINISH_ROUGHNESS,
  Material,
  Rocket,
  type AxialMethod,
  type MaterialType,
  type RocketComponent,
  type SeparationEvent,
  StructuralComponent,
} from './component';
import { equals } from './math';
import { javaDouble } from '../javaText';
import { BodyTube, NoseCone, SHAPES, type Shape, SymmetricComponent, Transition } from './body';
import { LaunchLug, RailButton } from './external';
import { EllipticalFinSet, FinSet, FreeformFinSet, TrapezoidFinSet, TubeFinSet, type CrossSection } from './finSet';
import {
  MassComponent,
  MassObject,
  Parachute,
  RecoveryDevice,
  ShockCord,
  Streamer,
  type DeployEvent,
} from './massObjects';
import { ParallelStage, PodSet, type AngleMethod, type RadiusMethod } from './assemblies';
import { Bulkhead, CenteringRing, CLUSTERS, EngineBlock, InnerTube, RingComponent, TubeCoupler } from './rings';

type Node = Record<string, unknown>;

// ---- JsonLite and ComponentFactory's checked readers ----

/** ComponentFactory.MAX_MAGNITUDE. */
const MAX_MAGNITUDE = 1e6;
const MAX_INSTANCE_COUNT = 64;
const MAX_FIN_COUNT = 8;
const MAX_LINE_COUNT = 1024;
/** Matches the browser's importLimits.MAX_FIN_POINTS. */
const MAX_FIN_POINTS = 10000;

const NON_NEGATIVE = new Set([
  'length',
  'thickness',
  'outerRadius',
  'innerRadius',
  'radius',
  'aftRadius',
  'foreRadius',
  'height',
  'rootChord',
  'tipChord',
  'diameter',
  'outerDiameter',
  'innerDiameter',
  'shoulderLength',
  'shoulderRadius',
  'shoulderThickness',
  'foreShoulderLength',
  'foreShoulderRadius',
  'foreShoulderThickness',
  'aftShoulderLength',
  'aftShoulderRadius',
  'aftShoulderThickness',
  'lineLength',
  'width',
  'cordLength',
  'stripLength',
  'stripWidth',
  'density',
  'surfaceDensity',
  'lineDensity',
  'filletDensity',
  'mass',
  'overrideMass',
  'filletRadius',
  'finLeRadius',
  'tabHeight',
  'tabLength',
  'flangeHeight',
  'baseHeight',
  'screwHeight',
  'instanceSeparation',
  'deployDelay',
  'deployAltitude',
  'cd',
  'ignitionDelay',
]);

/** A value the tree's JSON would carry: absent, null and non-finite numbers all read as absent. */
function raw(node: Node, key: string): unknown {
  const v = node[key];
  if (v === undefined || v === null) return undefined;
  if (typeof v === 'number' && !Number.isFinite(v)) return undefined;
  return v;
}

/**
 * getClass().getSimpleName() of the value JsonLite parsed the JSON text of `v` into ('null' for JSON's null, which
 * JSON.stringify writes for a non-finite number and for undefined in a list).
 */
function javaClass(v: unknown): string {
  if (v === undefined || v === null || (typeof v === 'number' && !Number.isFinite(v))) return 'null';
  if (typeof v === 'number') return 'Double';
  if (typeof v === 'boolean') return 'Boolean';
  if (typeof v === 'string') return 'String';
  return Array.isArray(v) ? 'ArrayList' : 'LinkedHashMap';
}

/** JsonLite.wrongType. */
function wrongType(key: string, v: unknown, want: string): Error {
  return new Error(`JSON: key '${key}' should be ${want}, got ${javaClass(v)}`);
}

/** JsonLite.dbl: a number or the fallback, unchecked. */
function jsonDbl(node: Node, key: string, fallback: number): number {
  const v = raw(node, key);
  if (v === undefined) return fallback;
  if (typeof v !== 'number') throw wrongType(key, v, 'a number');
  return v;
}

/** ComponentFactory.dbl: JsonLite.dbl within MAX_MAGNITUDE, and not negative for a size. */
function dbl(node: Node, key: string, fallback: number): number {
  const v = jsonDbl(node, key, fallback);
  if (Math.abs(v) > MAX_MAGNITUDE) {
    throw new Error(`'${key}' is out of range (got ${javaDouble(v)}; the limit is ${javaDouble(MAX_MAGNITUDE)})`);
  }
  if (v < 0 && NON_NEGATIVE.has(key)) throw new Error(`'${key}' must not be negative (got ${javaDouble(v)})`);
  return v;
}

function bool(node: Node, key: string, fallback: boolean): boolean {
  const v = raw(node, key);
  if (v === undefined) return fallback;
  if (typeof v !== 'boolean') throw wrongType(key, v, 'a boolean');
  return v;
}

function str(node: Node, key: string): string | null;
function str(node: Node, key: string, fallback: string): string;
function str(node: Node, key: string, fallback: string | null = null): string | null {
  const v = raw(node, key);
  if (v === undefined) return fallback;
  if (typeof v !== 'string') throw wrongType(key, v, 'a string');
  return v;
}

function count(node: Node, key: string, fallback: number, max: number, min = 1): number {
  const v = dbl(node, key, fallback);
  if (Number.isNaN(v) || v !== Math.floor(v) || v < min || v > max) {
    throw new Error(`'${key}' must be a whole number in ${min}..${max} (got ${javaDouble(v)})`);
  }
  return v;
}

function obj(node: Node, key: string): Node | null {
  const v = node[key];
  return typeof v === 'object' && v !== null && !Array.isArray(v) ? (v as Node) : null;
}

/** JsonLite.objList of 'children'. */
function children(node: Node): Node[] {
  const v = raw(node, 'children');
  if (v === undefined) return [];
  if (!Array.isArray(v)) throw wrongType('children', v, 'a list');
  return v.map((o: unknown) => {
    if (typeof o !== 'object' || o === null || Array.isArray(o)) {
      throw new Error(`JSON: every entry of 'children' should be an object, got ${javaClass(o)}`);
    }
    return o as Node;
  });
}

// ---- ComponentFactory.checkSize ----

const MAX_COMPONENTS = 1000;
const MAX_TOTAL_INSTANCES = 20000;
const MAX_AUTO_RADIUS_RUN = 16;

/** The running totals: parts, instances, and the current run of automatic radii. */
interface SizeTotals {
  parts: number;
  instances: number;
  run: number;
}

/** ComponentFactory.checkSize: refuses a tree too large to build in reasonable time, before any part is built. */
function checkSize(root: Node): void {
  sizeOf(root, 1, { parts: 0, instances: 0, run: 0 });
}

function sizeOf(node: Node, copies: number, totals: SizeTotals): void {
  for (const kid of children(node)) {
    if (++totals.parts > MAX_COMPONENTS) throw new Error(`The design has more than ${MAX_COMPONENTS} parts`);
    const here = copies * instancesOf(kid);
    totals.instances += here;
    if (totals.instances > MAX_TOTAL_INSTANCES) {
      throw new Error(
        `The design has more than ${MAX_TOTAL_INSTANCES} parts once pod, cluster, fin and instance counts are ` +
          'multiplied out',
      );
    }
    const auto = autoRadiusOf(kid);
    if (auto !== null) totals.run = auto ? totals.run + 1 : 0;
    if (totals.run > MAX_AUTO_RADIUS_RUN) {
      throw new Error(`The design has more than ${MAX_AUTO_RADIUS_RUN} automatic-radius parts in a row`);
    }
    // A pod's run continues the main line's count, and nothing inside it resets that count.
    const mainRun = totals.run;
    sizeOf(kid, here, totals);
    if (isAssembly(kid)) totals.run = mainRun;
  }
}

function isAssembly(node: Node): boolean {
  const type = str(node, 'type', '');
  return type === 'podset' || type === 'parallelstage';
}

/** Null for a part with no radius of its own to size; the flags `create` reads. */
function autoRadiusOf(node: Node): boolean | null {
  switch (str(node, 'type', '')) {
    case 'nosecone':
      return bool(node, 'aftRadiusAuto', false);
    case 'bodytube':
      return bool(node, 'outerRadiusAuto', false);
    case 'transition':
      return (
        bool(node, 'foreRadiusAuto', false) ||
        bool(node, 'aftRadiusAuto', false) ||
        Number.isNaN(jsonDbl(node, 'foreRadius', Number.NaN)) ||
        Number.isNaN(jsonDbl(node, 'aftRadius', Number.NaN))
      );
    default:
      return null;
  }
}

/** How many copies the kernel places of this node, and so of everything inside it. */
function instancesOf(node: Node): number {
  switch (str(node, 'type', '')) {
    case 'podset':
    case 'parallelstage':
      return count(node, 'instanceCount', 2, MAX_INSTANCE_COUNT);
    case 'launchlug':
    case 'railbutton':
    case 'centeringring':
    case 'bulkhead':
    case 'engineblock':
      return count(node, 'instanceCount', 1, MAX_INSTANCE_COUNT);
    case 'trapezoidfinset':
    case 'ellipticalfinset':
    case 'freeformfinset':
      return count(node, 'finCount', 3, MAX_FIN_COUNT);
    case 'tubefinset':
      return count(node, 'finCount', 6, MAX_FIN_COUNT);
    case 'innertube': {
      // An unknown name is refused when the tube is built.
      const cluster = str(node, 'cluster');
      const points = cluster !== null && Object.hasOwn(CLUSTERS, cluster) ? CLUSTERS[cluster] : undefined;
      return points === undefined ? 1 : points.length / 2;
    }
    default:
      return 1;
  }
}

/** ComponentFactory.enumKey: desktop writes `lower_stage_separation`. */
const enumKey = (name: string): string => name.toLowerCase().replaceAll('_', '');

/** ComponentFactory's refusal of an unknown enum name, with the names it lists. */
const unknownName = (what: string, name: string, expected: string): Error =>
  new Error(`Unknown ${what}: '${name}' (expected one of ${expected})`);

function shapeOf(name: string): Shape {
  const shape = (SHAPES as Record<string, Shape | undefined>)[enumKey(name)];
  if (!shape) throw unknownName('nose or transition shape', name, 'conical, ogive, ellipsoid, power, parabolic, haack');
  return shape;
}

function axialMethodOf(name: string): AxialMethod {
  const k = enumKey(name);
  if (k === 'top' || k === 'middle' || k === 'bottom' || k === 'absolute' || k === 'after') return k;
  throw unknownName('position method', name, 'top, middle, bottom, absolute, after');
}

function crossSectionOf(name: string): CrossSection {
  const k = enumKey(name);
  if (k === 'square' || k === 'rounded' || k === 'airfoil') return k;
  throw unknownName('fin cross-section', name, 'square, rounded, airfoil');
}

const IGNITION_EVENTS = new Set(['automatic', 'launch', 'ejectioncharge', 'burnout', 'never']);

/** OpenRocketEngine.ignitionEventOf. */
export function ignitionEventOf(name: string): string {
  const k = enumKey(name);
  if (!IGNITION_EVENTS.has(k)) throw new Error(`Unknown ignition event: ${name}`);
  return k;
}

const MASS_COMPONENT_TYPES = new Set([
  'masscomponent',
  'altimeter',
  'flightcomputer',
  'deploymentcharge',
  'tracker',
  'payload',
  'recoveryhardware',
  'battery',
]);
const DEPLOY_EVENTS = new Set(['launch', 'ejection', 'apogee', 'altitude', 'lowerstageseparation', 'never']);
const FINISHES = new Set([
  'rough',
  'roughunfinished',
  'unfinished',
  'normal',
  'regular',
  'smooth',
  'polished',
  'finishpolished',
  'optimum',
  'mirror',
]);
const AIRFOILS = new Set(['hexagonal', 'naca', 'doublewedge', 'biconvex', 'hexbluntbase', 'singlewedge']);
const SEPARATION_EVENTS = new Set([
  'launch',
  'ignition',
  'burnout',
  'ejection',
  'upperignition',
  'altitudeascending',
  'apogee',
  'altitudedescending',
  'never',
]);

function checkEnum(value: string | null, known: Set<string>, what: string, expected: string): void {
  if (value !== null && !known.has(enumKey(value))) throw unknownName(what, value, expected);
}

const newMaterial = (type: MaterialType, name: string, density: number): Material => new Material(type, name, density);

/** ComponentFactory.applyDeployment: the default deployment configuration, deployAltitude in m above the site. */
function applyDeployment(device: RecoveryDevice, node: Node): void {
  const event = str(node, 'deployEvent');
  checkEnum(event, DEPLOY_EVENTS, 'deploy event', 'launch, ejection, apogee, altitude, lower_stage_separation, never');
  if (event !== null) device.deployEvent = enumKey(event) as DeployEvent;
  const altitude = dbl(node, 'deployAltitude', Number.NaN);
  if (!Number.isNaN(altitude)) device.setDeployAltitude(altitude);
  const delay = dbl(node, 'deployDelay', Number.NaN);
  if (!Number.isNaN(delay)) device.setDeployDelay(delay);
}

/** Checks only: the default ignition changes no flight, and none of it reaches mass. */
function defaultIgnition(node: Node): void {
  const event = str(node, 'ignitionEvent');
  if (event !== null) ignitionEventOf(event);
  dbl(node, 'ignitionDelay', Number.NaN);
}

/** ComponentFactory.create. */
// eslint-disable-next-line max-lines-per-function, complexity -- one case per component type, as ComponentFactory's switch
function create(node: Node): RocketComponent {
  const type = str(node, 'type', '');
  let c: RocketComponent;
  switch (type) {
    case 'nosecone': {
      const nose = new NoseCone(
        shapeOf(str(node, 'shape', 'ogive')),
        dbl(node, 'length', 0.15),
        dbl(node, 'aftRadius', 0.025),
      );
      nose.setThickness(dbl(node, 'thickness', 0.002));
      const shapeParam = dbl(node, 'shapeParameter', Number.NaN);
      if (!Number.isNaN(shapeParam)) nose.setShapeParameter(shapeParam);
      nose.setFilled(bool(node, 'filled', false));
      // Before the shoulder: setFlipped moves a shoulder through the clamping setter.
      nose.setFlipped(bool(node, 'flipped', false));
      const shR = dbl(node, 'shoulderRadius', Number.NaN);
      if (!Number.isNaN(shR)) nose.setShoulderRadius(shR, false);
      const shL = dbl(node, 'shoulderLength', Number.NaN);
      if (!Number.isNaN(shL)) nose.setShoulderLength(shL);
      // Always set, after the length: setShoulderLength seeds a new shoulder with the part's wall.
      nose.setShoulderThickness(dbl(node, 'shoulderThickness', 0));
      nose.setShoulderCapped(bool(node, 'shoulderCapped', false));
      if (bool(node, 'aftRadiusAuto', false)) nose.setBaseRadiusAutomatic(true);
      c = nose;
      break;
    }
    case 'bodytube': {
      const tube = new BodyTube(
        dbl(node, 'length', 0.2),
        dbl(node, 'outerRadius', 0.025),
        dbl(node, 'thickness', 0.002),
      );
      tube.setMotorMount(bool(node, 'motorMount', false));
      tube.setMotorOverhang(dbl(node, 'motorOverhang', 0));
      defaultIgnition(node);
      tube.setFilled(bool(node, 'filled', false));
      // After the constructor, which would turn the flag off.
      if (bool(node, 'outerRadiusAuto', false)) tube.setOuterRadiusAutomatic(true);
      c = tube;
      break;
    }
    case 'trapezoidfinset': {
      const fins = new TrapezoidFinSet(
        count(node, 'finCount', 3, MAX_FIN_COUNT),
        dbl(node, 'rootChord', 0.05),
        dbl(node, 'tipChord', 0.05),
        dbl(node, 'sweep', 0.025),
        dbl(node, 'height', 0.03),
      );
      fins.setThickness(dbl(node, 'thickness', 0.003));
      fins.setCantAngle(dbl(node, 'cant', 0));
      fins.setCrossSection(crossSectionOf(str(node, 'crossSection', 'square')));
      c = fins;
      break;
    }
    case 'innertube': {
      const tube = new InnerTube();
      tube.setLength(dbl(node, 'length', 0.07));
      tube.setOuterRadius(dbl(node, 'outerRadius', 0.0095));
      tube.setThickness(dbl(node, 'thickness', 0.0005));
      tube.setMotorMount(bool(node, 'motorMount', false));
      tube.setMotorOverhang(dbl(node, 'motorOverhang', 0));
      defaultIgnition(node);
      const clusterName = str(node, 'cluster');
      if (clusterName !== null && clusterName !== '') {
        const points = Object.hasOwn(CLUSTERS, clusterName) ? CLUSTERS[clusterName] : undefined;
        if (points === undefined) throw new Error(`Unknown cluster configuration: ${clusterName}`);
        tube.setClusterConfiguration(points);
        tube.setClusterScale(dbl(node, 'clusterScale', 1.0));
        tube.setClusterRotation(dbl(node, 'clusterRotation', 0.0));
      }
      // Applies without a cluster too: desktop's split cluster leaves offset single tubes.
      tube.setRadialPosition(dbl(node, 'radialPosition', 0.0));
      tube.setRadialDirection(dbl(node, 'radialDirection', 0.0));
      c = tube;
      break;
    }
    case 'tubecoupler': {
      const tc = new TubeCoupler();
      tc.setLength(dbl(node, 'length', 0.06));
      const or = dbl(node, 'outerRadius', Number.NaN);
      if (Number.isNaN(or)) tc.setOuterRadiusAutomatic(true);
      else tc.setOuterRadius(or);
      tc.setThickness(dbl(node, 'thickness', 0.002));
      c = tc;
      break;
    }
    case 'centeringring': {
      const ring = new CenteringRing();
      ring.setLength(dbl(node, 'length', 0.002));
      const or = dbl(node, 'outerRadius', Number.NaN);
      if (!Number.isNaN(or)) ring.setOuterRadius(or);
      const ir = dbl(node, 'innerRadius', Number.NaN);
      if (!Number.isNaN(ir)) ring.setInnerRadius(ir);
      c = ring;
      break;
    }
    case 'bulkhead': {
      const b = new Bulkhead();
      b.setLength(dbl(node, 'length', 0.002));
      const or = dbl(node, 'outerRadius', Number.NaN);
      if (!Number.isNaN(or)) b.setOuterRadius(or);
      c = b;
      break;
    }
    case 'engineblock': {
      const eb = new EngineBlock();
      eb.setLength(dbl(node, 'length', 0.005));
      const or = dbl(node, 'outerRadius', Number.NaN);
      if (!Number.isNaN(or)) eb.setOuterRadius(or);
      eb.setThickness(dbl(node, 'thickness', 0.005));
      c = eb;
      break;
    }
    case 'launchlug': {
      const lug = new LaunchLug();
      lug.setLength(dbl(node, 'length', 0.03));
      lug.setOuterRadius(dbl(node, 'outerRadius', 0.005));
      lug.setThickness(dbl(node, 'thickness', 0.001));
      lug.setAngleOffset(dbl(node, 'angleOffset', Math.PI));
      c = lug;
      break;
    }
    case 'railbutton': {
      const rb = new RailButton();
      const od = dbl(node, 'outerDiameter', Number.NaN);
      if (!Number.isNaN(od)) rb.setOuterDiameter(od);
      rb.setAngleOffset(dbl(node, 'angleOffset', Math.PI));
      // The height setters clamp against each other: clear base and flange before the total.
      const rbH = dbl(node, 'height', rb.getTotalHeight());
      const rbBase = dbl(node, 'baseHeight', rb.getBaseHeight());
      const rbFlange = dbl(node, 'flangeHeight', rb.getFlangeHeight());
      rb.setBaseHeight(0);
      rb.setFlangeHeight(0);
      rb.setTotalHeight(rbH);
      rb.setBaseHeight(rbBase);
      rb.setFlangeHeight(rbFlange);
      const rbId = dbl(node, 'innerDiameter', Number.NaN);
      if (!Number.isNaN(rbId)) rb.setInnerDiameter(rbId);
      const rbScrew = dbl(node, 'screwHeight', Number.NaN);
      if (!Number.isNaN(rbScrew)) rb.setScrewHeight(rbScrew);
      // astra's own: a protuberance carrier guides nothing.
      rb.launchGuide = bool(node, 'launchGuide', true);
      c = rb;
      break;
    }
    case 'parachute': {
      const p = new Parachute();
      p.setLength(dbl(node, 'length', 0.025));
      const pR = dbl(node, 'radius', Number.NaN);
      if (!Number.isNaN(pR)) p.setRadius(pR);
      p.setDiameter(dbl(node, 'diameter', 0.3));
      const cd = dbl(node, 'cd', Number.NaN);
      if (!Number.isNaN(cd)) p.setCD(cd);
      p.setLineCount(count(node, 'lineCount', 6, MAX_LINE_COUNT, 0));
      p.setLineLength(dbl(node, 'lineLength', 0.3));
      const surf = dbl(node, 'surfaceDensity', Number.NaN);
      if (!Number.isNaN(surf)) p.setMaterial(newMaterial('surface', str(node, 'surfaceMaterialName', 'custom'), surf));
      const line = dbl(node, 'lineDensity', Number.NaN);
      if (!Number.isNaN(line)) p.setLineMaterial(newMaterial('line', str(node, 'lineMaterialName', 'custom'), line));
      p.drogue = bool(node, 'drogue', false);
      applyDeployment(p, node);
      c = p;
      break;
    }
    case 'shockcord': {
      const sc = new ShockCord();
      sc.setLength(dbl(node, 'length', 0.025));
      const scR = dbl(node, 'radius', Number.NaN);
      if (!Number.isNaN(scR)) sc.setRadius(scR);
      sc.setCordLength(dbl(node, 'cordLength', 0.4));
      const cordLine = dbl(node, 'lineDensity', Number.NaN);
      if (!Number.isNaN(cordLine))
        sc.setMaterial(newMaterial('line', str(node, 'lineMaterialName', 'custom'), cordLine));
      c = sc;
      break;
    }
    case 'transition': {
      const t = new Transition();
      t.setShapeType(shapeOf(str(node, 'shape', 'conical')));
      // Must follow setShapeType, which resets it to the default.
      const shapeParam = dbl(node, 'shapeParameter', Number.NaN);
      if (!Number.isNaN(shapeParam)) t.setShapeParameter(shapeParam);
      // Absent keeps setShapeType's default (clipped where clippable), as desktop.
      const clippedRaw = node['clipped'];
      if (typeof clippedRaw === 'boolean') t.setClipped(clippedRaw);
      t.setLength(dbl(node, 'length', 0.075));
      const fore = dbl(node, 'foreRadius', Number.NaN);
      if (bool(node, 'foreRadiusAuto', false) || Number.isNaN(fore)) t.setForeRadiusAutomatic(true);
      else t.setForeRadius(fore);
      const aft = dbl(node, 'aftRadius', Number.NaN);
      if (bool(node, 'aftRadiusAuto', false) || Number.isNaN(aft)) t.setAftRadiusAutomatic(true);
      else t.setAftRadius(aft);
      t.setThickness(dbl(node, 'thickness', 0.002));
      t.setFilled(bool(node, 'filled', false));
      // Unclamped, as desktop's .ork loader: a clamp would cut an automatic end to DEFAULT_RADIUS.
      const fShR = dbl(node, 'foreShoulderRadius', Number.NaN);
      if (!Number.isNaN(fShR)) t.setForeShoulderRadius(fShR, false);
      const fShL = dbl(node, 'foreShoulderLength', Number.NaN);
      if (!Number.isNaN(fShL)) t.setForeShoulderLength(fShL);
      const aShR = dbl(node, 'aftShoulderRadius', Number.NaN);
      if (!Number.isNaN(aShR)) t.setAftShoulderRadius(aShR, false);
      const aShL = dbl(node, 'aftShoulderLength', Number.NaN);
      if (!Number.isNaN(aShL)) t.setAftShoulderLength(aShL);
      // Always set, after the lengths: they seed a new shoulder with the part's wall.
      t.setForeShoulderThickness(dbl(node, 'foreShoulderThickness', 0));
      t.setAftShoulderThickness(dbl(node, 'aftShoulderThickness', 0));
      // The nose cone's single `shoulderCapped` key is the aft fallback.
      t.setForeShoulderCapped(bool(node, 'foreShoulderCapped', false));
      t.setAftShoulderCapped(bool(node, 'aftShoulderCapped', bool(node, 'shoulderCapped', false)));
      c = t;
      break;
    }
    case 'masscomponent': {
      const m = new MassComponent();
      m.setComponentMass(dbl(node, 'mass', 0));
      m.setLength(dbl(node, 'length', 0.025));
      m.setRadius(dbl(node, 'radius', 0.0125));
      checkEnum(
        str(node, 'massComponentType', 'masscomponent'),
        MASS_COMPONENT_TYPES,
        'mass component type',
        'masscomponent, altimeter, flightcomputer, deploymentcharge, tracker, payload, recoveryhardware, battery',
      );
      c = m;
      break;
    }
    case 'ellipticalfinset': {
      const fins = new EllipticalFinSet();
      fins.setFinCount(count(node, 'finCount', 3, MAX_FIN_COUNT));
      fins.setLength(dbl(node, 'rootChord', 0.05));
      fins.setHeight(dbl(node, 'height', 0.05));
      fins.setThickness(dbl(node, 'thickness', 0.003));
      fins.setCantAngle(dbl(node, 'cant', 0));
      fins.setCrossSection(crossSectionOf(str(node, 'crossSection', 'square')));
      c = fins;
      break;
    }
    case 'freeformfinset': {
      const fins = new FreeformFinSet();
      fins.setFinCount(count(node, 'finCount', 3, MAX_FIN_COUNT));
      fins.setThickness(dbl(node, 'thickness', 0.003));
      fins.setCantAngle(dbl(node, 'cant', 0));
      fins.setCrossSection(crossSectionOf(str(node, 'crossSection', 'square')));
      const rawPoints = node['points'];
      // JSON carries a non-finite number as null, which is no Double.
      if (Array.isArray(rawPoints)) {
        fins.setPoints(finPointsOf(rawPoints));
        // The kernel silently rolls a self-intersecting outline back to the default fin.
        if (fins.isOutlineRefused()) {
          throw new Error(
            `Fin set "${str(node, 'name', 'freeform fin set')}": its outline crosses or touches itself, so it ` +
              'cannot be simulated. Redraw it in the fin editor.',
          );
        }
      }
      c = fins;
      break;
    }
    case 'tubefinset': {
      const fins = new TubeFinSet();
      fins.setFinCount(count(node, 'finCount', 6, MAX_FIN_COUNT));
      fins.setLength(dbl(node, 'length', 0.1));
      const or = dbl(node, 'outerRadius', Number.NaN);
      if (!Number.isNaN(or)) fins.setOuterRadius(or);
      // TubeFinSet is not a FinSet, so the common rotation below misses it.
      const tubeRot = dbl(node, 'rotation', 0);
      if (tubeRot !== 0) fins.setBaseRotation(tubeRot);
      c = fins;
      break;
    }
    case 'streamer': {
      const st = new Streamer();
      st.setLength(dbl(node, 'length', 0.025));
      const sR = dbl(node, 'radius', Number.NaN);
      if (!Number.isNaN(sR)) st.setRadius(sR);
      st.setStripLength(dbl(node, 'stripLength', 0.5));
      st.setStripWidth(dbl(node, 'stripWidth', 0.05));
      const cd = dbl(node, 'cd', Number.NaN);
      if (!Number.isNaN(cd)) st.setCD(cd);
      const surf = dbl(node, 'surfaceDensity', Number.NaN);
      if (!Number.isNaN(surf)) st.setMaterial(newMaterial('surface', str(node, 'surfaceMaterialName', 'custom'), surf));
      st.drogue = bool(node, 'drogue', false);
      applyDeployment(st, node);
      c = st;
      break;
    }
    // Placed after attach (applyAssembly): their setters need a parent.
    case 'podset':
      c = new PodSet();
      break;
    case 'parallelstage':
      c = new ParallelStage();
      break;
    default:
      throw new Error(`Unknown component type: '${type}'`);
  }

  const name = str(node, 'name');
  if (name !== null) c.setName(name);
  const density = dbl(node, 'density', Number.NaN);
  if (!Number.isNaN(density) && density > 0) {
    const m = newMaterial('bulk', str(node, 'materialName', 'custom'), density);
    if (c instanceof ExternalComponent) c.setMaterial(m);
    else if (c instanceof StructuralComponent) c.setMaterial(m);
  }
  // Read on every part, but only an external part's is used, and so checked.
  const finish = str(node, 'finish');
  if (finish !== null && c instanceof ExternalComponent) {
    checkEnum(
      finish,
      FINISHES,
      'surface finish',
      'rough, roughunfinished, unfinished, normal, smooth, polished, finishpolished, optimum, mirror',
    );
    c.roughness = FINISH_ROUGHNESS[enumKey(finish)]!;
  }
  str(node, 'comment');
  if (c instanceof FinSet) {
    const rot = dbl(node, 'rotation', 0);
    if (rot !== 0) c.setAngleOffset(rot);
    const section = str(node, 'airfoilSection');
    if (section !== null && !AIRFOILS.has(section.toLowerCase()))
      throw new Error(`Unknown airfoilSection '${section}'`);
    if (section !== null) c.setAirfoilSection(section.toLowerCase());
    c.setAirfoilLeDiamond(dbl(node, 'airfoilLeDiamond', 0));
    c.setAirfoilTeDiamond(dbl(node, 'airfoilTeDiamond', 0));
    c.setFinLeRadius(dbl(node, 'finLeRadius', 0));
    const filletRadius = dbl(node, 'filletRadius', 0);
    if (filletRadius > 0) c.setFilletRadius(filletRadius);
    // Kept even at a 0 radius, as desktop does.
    const filletDensity = dbl(node, 'filletDensity', Number.NaN);
    if (!Number.isNaN(filletDensity) && filletDensity > 0) {
      c.setFilletMaterial(newMaterial('bulk', str(node, 'filletMaterialName', 'custom'), filletDensity));
    }
  }
  // LineInstanceable and not RingInstanceable.
  if (c instanceof CenteringRing || c instanceof Bulkhead || c instanceof LaunchLug || c instanceof RailButton) {
    c.setInstanceCount(count(node, 'instanceCount', 1, MAX_INSTANCE_COUNT));
    const sep = dbl(node, 'instanceSeparation', Number.NaN);
    if (!Number.isNaN(sep)) c.setInstanceSeparation(sep);
  }
  if (c instanceof RingComponent || c instanceof MassObject) {
    c.setRadialPosition(dbl(node, 'radialPosition', 0));
    c.setRadialDirection(dbl(node, 'radialDirection', 0));
  }
  // After the explicit radii, which turn the flag off.
  if (bool(node, 'outerRadiusAuto', false)) {
    if (
      c instanceof CenteringRing ||
      c instanceof Bulkhead ||
      c instanceof TubeCoupler ||
      c instanceof EngineBlock ||
      c instanceof TubeFinSet
    ) {
      c.setOuterRadiusAutomatic(true);
    }
  }
  if (c instanceof CenteringRing && bool(node, 'innerRadiusAuto', false)) c.setInnerRadiusAutomatic(true);
  if (c instanceof MassObject && bool(node, 'radiusAuto', false)) c.setRadiusAutomatic(true);
  if (c instanceof RecoveryDevice && bool(node, 'cdAuto', false)) c.setCDAutomatic(true);
  if (c instanceof Parachute && bool(node, 'lineLengthAuto', false)) c.setLineLengthAutomatic(true);
  if (c instanceof ShockCord && bool(node, 'cordLengthAuto', false)) c.setCordLengthAutomatic(true);
  applyOverrides(c, node);
  const position = obj(node, 'position');
  // An assembly is placed by applyAssembly once it has a parent.
  if (position !== null && !(c instanceof PodSet || c instanceof ParallelStage)) {
    c.setAxialMethod(axialMethodOf(str(position, 'method', 'top')));
    c.setAxialOffset(dbl(position, 'offset', 0));
  }
  return c;
}

/** ComponentFactory.applyOverrides. */
function applyOverrides(c: RocketComponent, node: Node): void {
  const overrideMass = dbl(node, 'overrideMass', Number.NaN);
  if (!Number.isNaN(overrideMass)) {
    c.setOverrideMass(overrideMass);
    c.setMassOverridden(true);
  }
  const overrideCGX = dbl(node, 'overrideCGX', Number.NaN);
  if (!Number.isNaN(overrideCGX)) {
    c.setOverrideCGX(overrideCGX);
    c.setCGOverridden(true);
  }
  const overrideCD = dbl(node, 'overrideCD', Number.NaN);
  if (!Number.isNaN(overrideCD)) {
    c.setOverrideCD(overrideCD);
    c.setCDOverridden(true);
  }
  if (bool(node, 'overrideSubcomponentsMass', false)) c.setSubcomponentsOverriddenMass(true);
  if (bool(node, 'overrideSubcomponentsCG', false)) c.setSubcomponentsOverriddenCG(true);
  if (bool(node, 'overrideSubcomponentsCD', false)) c.setSubcomponentsOverriddenCD(true);
  // astra's own: set only by the shroud and drag bump carriers (bodyAttachments.ts).
  const mode = str(node, 'cdBodyMode');
  if (mode === 'ratio' || mode === 'scaled') {
    c.cdBody = {
      mode: mode === 'ratio' ? CD_BODY_RATIO : CD_BODY_SCALED,
      includesBase: bool(node, 'cdBodyIncludesBase', true),
      ratio: dbl(node, 'cdBodyRatio', Number.NaN),
      referenceRadius: dbl(node, 'cdReferenceRadius', Number.NaN),
    };
  }
}

/** ComponentFactory.attachChildren. */
function attachChildren(parent: RocketComponent, node: Node, ids: Map<string, RocketComponent>): void {
  for (const kid of children(node)) {
    const child = create(kid);
    parent.addChild(child);
    applyWallThickness(child, kid);
    if (child instanceof PodSet || child instanceof ParallelStage) applyAssembly(child, kid);
    if (child instanceof FinSet) applyFinTabs(child, kid);
    const id = str(kid, 'id');
    if (id !== null) ids.set(id, child);
    attachChildren(child, kid, ids);
  }
}

/** setThickness clamps against an automatic outer radius that resolves only after addChild. */
function applyWallThickness(child: RocketComponent, node: Node): void {
  if (child instanceof TubeCoupler) child.setThickness(dbl(node, 'thickness', 0.002));
  else if (child instanceof EngineBlock) child.setThickness(dbl(node, 'thickness', 0.005));
  else if (child instanceof TubeFinSet) {
    const th = dbl(node, 'thickness', Number.NaN);
    if (!Number.isNaN(th)) child.setThickness(th);
  }
}

/** ComponentFactory.applyAssembly: after addChild, since these setters read the parent. */
function applyAssembly(child: PodSet | ParallelStage, node: Node): void {
  child.setInstanceCount(count(node, 'instanceCount', 2, MAX_INSTANCE_COUNT));
  child.setRadiusMethod(radiusMethodOf(str(node, 'radiusMethod', 'relative')));
  child.setRadiusOffset(dbl(node, 'radiusOffset', 0));
  child.setAngleOffset(dbl(node, 'angleOffset', 0));
  if (child instanceof ParallelStage) child.setAngleMethod(angleMethodOf(str(node, 'angleMethod', 'relative')));
  const position = obj(node, 'position');
  if (position !== null) {
    child.setAxialMethod(axialMethodOf(str(position, 'method', 'bottom')));
    child.setAxialOffset(dbl(position, 'offset', 0));
  }
  if (child instanceof ParallelStage) checkSeparation(child, node);
}

/** ComponentFactory's freeform `points`: [[x, y], ...] numbers, 3 to 10000 of them, each within MAX_MAGNITUDE. */
function finPointsOf(list: unknown[]): { x: number; y: number }[] {
  if (list.length > MAX_FIN_POINTS) {
    throw new Error(`freeformfinset has ${list.length} points; the limit is ${MAX_FIN_POINTS}`);
  }
  const pts = list.map((row, i) => {
    if (!Array.isArray(row) || row.length < 2 || !Number.isFinite(row[0]) || !Number.isFinite(row[1])) {
      throw new Error('freeformfinset points must be [[x,y],...] numbers');
    }
    const x = row[0] as number;
    const y = row[1] as number;
    if (Math.abs(x) > MAX_MAGNITUDE || Math.abs(y) > MAX_MAGNITUDE) {
      throw new Error(`freeformfinset point ${i} is out of range (the limit is ${javaDouble(MAX_MAGNITUDE)})`);
    }
    return { x, y };
  });
  if (pts.length < 3) throw new Error('freeformfinset needs at least 3 points');
  return pts;
}

function radiusMethodOf(name: string): RadiusMethod {
  const k = enumKey(name);
  if (k === 'free' || k === 'surface' || k === 'coaxial' || k === 'relative') return k;
  throw unknownName('radius method', name, 'relative, free, surface, coaxial');
}

function angleMethodOf(name: string): AngleMethod {
  const k = enumKey(name);
  if (k === 'relative' || k === 'fixed' || k === 'mirrorxy') return k;
  throw unknownName('angle method', name, 'relative, fixed, mirror_xy');
}

/** Post-attach: setTabHeight clamps against the parent body radius. */
function applyFinTabs(fins: FinSet, node: Node): void {
  const tabHeight = dbl(node, 'tabHeight', 0);
  const tabLength = dbl(node, 'tabLength', 0);
  if (tabHeight <= 0 || tabLength <= 0) return;
  fins.setTabOffsetMethod(axialMethodOf(str(node, 'tabOffsetMethod', 'middle')));
  fins.setTabLength(tabLength);
  fins.setTabOffset(dbl(node, 'tabOffset', 0));
  fins.setTabHeight(tabHeight);
}

/** Desktop parity: its .ork loader reads `<isflipped>` last, after attach. */
function settleFlippedShoulders(node: Node, ids: Map<string, RocketComponent>): void {
  for (const kid of children(node)) {
    const id = str(kid, 'id');
    const c = id === null ? undefined : ids.get(id);
    if (c instanceof NoseCone && c.isFlipped()) {
      const r = dbl(kid, 'shoulderRadius', Number.NaN);
      if (!Number.isNaN(r)) c.setShoulderRadius(r);
      c.setShoulderThickness(dbl(kid, 'shoulderThickness', 0));
    }
    settleFlippedShoulders(kid, ids);
  }
}

/** Reapplied once built: the build clamp used a radius that may not have settled. */
function settleFinTabs(node: Node, ids: Map<string, RocketComponent>): void {
  for (const kid of children(node)) {
    const id = str(kid, 'id');
    const c = id === null ? undefined : ids.get(id);
    if (c instanceof FinSet && dbl(kid, 'tabHeight', 0) > 0 && dbl(kid, 'tabLength', 0) > 0) {
      // Zeroed first: setTabHeight returns early on an unchanged depth.
      c.setTabHeight(0, false);
      c.setTabHeight(dbl(kid, 'tabHeight', 0));
    }
    settleFinTabs(kid, ids);
  }
}

/** OpenRocketEngine.settleAutoRadii: read every body part's radii until a pass moves none. */
function settleAutoRadii(rocket: Rocket): void {
  const parts: SymmetricComponent[] = [];
  for (const c of rocket.iterate(true)) if (c instanceof SymmetricComponent) parts.push(c);
  let last: number[] | null = null;
  for (let pass = 0; pass <= parts.length; pass++) {
    const radii: number[] = [];
    for (const p of parts) radii.push(p.getForeRadius(), p.getAftRadius());
    const before: number[] | null = last;
    if (before !== null && before.length === radii.length && radii.every((r, i) => Object.is(r, before[i]))) return;
    last = radii;
  }
}

/**
 * OpenRocketEngine.applySeparationConfig: the nozzle exit diameter, and the stage's StageSeparationConfiguration
 * (its setters ignore a value within MathUtil.equals of the current one). JsonLite's readers: no range checks.
 */
function checkSeparation(stage: AxialStage, stageNode: Node): void {
  const nozzleExitDiameter = jsonDbl(stageNode, 'nozzleExitDiameter', Number.NaN);
  if (!Number.isNaN(nozzleExitDiameter) && nozzleExitDiameter > 0) stage.nozzleExitDiameter = nozzleExitDiameter;
  const event = str(stageNode, 'separationEvent');
  const delay = jsonDbl(stageNode, 'separationDelay', Number.NaN);
  const altitude = jsonDbl(stageNode, 'separationAltitude', Number.NaN);
  if (!Number.isNaN(delay) && !Number.isFinite(delay)) {
    throw new Error(`separationDelay must be finite (got ${delay})`);
  }
  if (event !== null && !SEPARATION_EVENTS.has(enumKey(event))) throw new Error(`Unknown separation event: ${event}`);
  if (event !== null) stage.separationEvent = enumKey(event) as SeparationEvent;
  if (!Number.isNaN(delay) && !equals(stage.separationDelay, delay)) stage.separationDelay = delay;
  if (!Number.isNaN(altitude) && !equals(stage.separationAltitude, altitude)) stage.separationAltitude = altitude;
}

export interface BuiltRocket {
  rocket: Rocket;
  /** App id to part, stages included. */
  ids: Map<string, RocketComponent>;
}

/** OpenRocketEngine.buildRocket: stage 0 is the sustainer, as on the desktop. */
export function buildRocket(tree: RocketTree): BuiltRocket {
  const treeNode = tree as unknown as Node;
  const rocket = new Rocket();
  const name = str(treeNode, 'name');
  if (name !== null) rocket.setName(name);
  const comps = raw(treeNode, 'components');
  if (comps !== undefined && !Array.isArray(comps)) {
    throw new Error(`'components' must be a list, got ${javaClass(comps)}`);
  }
  // Before any part is built: the size check is what keeps a crafted file from stalling the build.
  checkSize({ children: comps });
  const topLevel = children({ children: comps });
  const staged = topLevel.some((o) => o['type'] === 'stage');
  const ids = new Map<string, RocketComponent>();
  if (staged) {
    for (const stageNode of topLevel) {
      if (stageNode['type'] !== 'stage') {
        throw new Error('Top level mixes stage and component nodes: with stages, EVERY top-level node must be a stage');
      }
      const stage = new AxialStage();
      const stageName = str(stageNode, 'name');
      if (stageName !== null) stage.setName(stageName);
      rocket.addChild(stage);
      const stageId = str(stageNode, 'id');
      if (stageId !== null) ids.set(stageId, stage);
      checkSeparation(stage, stageNode);
      attachChildren(stage, stageNode, ids);
      applyOverrides(stage, stageNode);
    }
  } else {
    const first = new AxialStage();
    rocket.addChild(first);
    attachChildren(first, { children: topLevel }, ids);
  }

  rocket.enableEvents();
  settleAutoRadii(rocket);
  // Must follow enableEvents: only then do middle/bottom fin sets sit at their true station.
  const roots = staged ? topLevel : [{ children: topLevel }];
  for (const root of roots) {
    settleFlippedShoulders(root, ids);
    settleFinTabs(root, ids);
  }
  return { rocket, ids };
}
