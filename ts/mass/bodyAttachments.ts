// mmrocket-sim's camera shroud (`fairing`) and drag bump (`protuberance`), turned into the parts astra builds, as
// mmrocket-sim's treeModel.engineTree turns them into the carriers its patched kernel flies. The carriers' drag is
// flown by the kernel's CD_BODY_* overrides (kernel/src/aero/mod.rs). buildAstraDesign applies this to every tree.
import type { ComponentNode, ComponentPosition, RocketTree } from '../../../web/src/engine/types';
import { fairingEnds } from './fairingEnds';

/** Hoerner's frontal-area drag coefficients for a shroud's ends (mmrocket-sim FAIRING_CD_FRONTAL). */
const FAIRING_CD_FRONTAL: Record<string, number> = { streamlined: 0.25, halfround: 0.55, box: 1.05 };

const num = (n: ComponentNode, key: string, fallback: number): number => {
  const v = n[key];
  return typeof v === 'number' && Number.isFinite(v) ? v : fallback;
};

const isNode = (n: unknown): n is ComponentNode => typeof n === 'object' && n !== null && !Array.isArray(n);

/** The radius a body part sets the reference by, or none. An automatic end with no neighbor reads 0.025 m. */
function bodyRadius(n: ComponentNode): number | null {
  switch (n.type) {
    case 'bodytube':
      return num(n, 'outerRadius', 0.025);
    case 'nosecone':
      return num(n, 'aftRadius', 0.025);
    case 'transition':
      return Math.max(num(n, 'foreRadius', 0.025), num(n, 'aftRadius', 0.025));
    default:
      return null;
  }
}

/** The kernel's reference radius (ReferenceType.MAXIMUM): the largest body radius; 0.005 m when under half a mm. */
function referenceRadius(nodes: readonly ComponentNode[]): number {
  let r = 0;
  const walk = (list: readonly ComponentNode[]) => {
    for (const n of list) {
      const own = bodyRadius(n);
      if (own !== null && own > r) r = own;
      if (Array.isArray(n.children)) walk(n.children.filter(isNode));
    }
  };
  walk(nodes);
  return 2 * r < 0.001 ? 0.005 : r;
}

/** A part's mount radius, the surface it sits on: 0 off a body part. */
const mountRadius = (parent: ComponentNode | null): number => (parent ? (bodyRadius(parent) ?? 0) : 0);

/** A shroud's frontal area on a tube of radius R: its W×H face plus the crescent between its flat underside and the tube. */
export function surfaceBumpFrontalArea(r: number, w: number, h: number): number {
  if (!(r > 0 && w > 0 && h > 0)) return w * h;
  const a = Math.min(w / 2, r);
  const gap = 2 * a * r - r * r * Math.asin(a / r) - a * Math.sqrt(r * r - a * a);
  return w * h + gap;
}

const AXIAL_METHODS: ReadonlySet<string> = new Set(['top', 'middle', 'bottom', 'absolute', 'after']);

/**
 * mmrocket-sim's position for its parts: middle of the parent when none is stated. A stated one reads as the app
 * reads it (web/src/tree/nodeProps.ts positionOf): the method lowercased, top when unknown, a non-number offset 0.
 */
function partPosition(n: ComponentNode): ComponentPosition {
  const raw = n.position as Partial<ComponentPosition> | null | undefined;
  if (!raw) return { method: 'middle', offset: 0 };
  const stated = typeof raw.method === 'string' ? raw.method.toLowerCase() : '';
  const method = AXIAL_METHODS.has(stated) ? (stated as ComponentPosition['method']) : 'top';
  const offset = typeof raw.offset === 'number' && Number.isFinite(raw.offset) ? raw.offset : 0;
  return raw.ork ? { method, offset, ork: raw.ork } : { method, offset };
}

/** Keys a carrier keeps of its part: who it is, and how it is drawn or ignored. */
const identity = (n: ComponentNode): ComponentNode => {
  const out: ComponentNode = { type: n.type };
  for (const key of ['id', 'name', 'finish', 'ignored']) if (n[key] !== undefined) out[key] = n[key];
  return out;
};

/** A shroud as mmrocket-sim flies it: a one-fin freeform strake of its outline, carrying its drag and mass. */
function fairingCarrier(n: ComponentNode, parent: ComponentNode | null, rRef: number): ComponentNode | null {
  const length = num(n, 'length', 0.08);
  const width = num(n, 'width', 0.025);
  const height = num(n, 'height', 0.02);
  if (!(length > 0 && height > 0 && width > 0)) return null;
  const { fore, aft } = fairingEnds(n);
  const cd = ((FAIRING_CD_FRONTAL[fore] ?? 0.55) + (FAIRING_CD_FRONTAL[aft] ?? 0.55)) / 2;
  const rf = fore === 'streamlined' ? 0.3 * length : 0;
  const ra = aft === 'streamlined' ? 0.3 * length : 0;
  const area = surfaceBumpFrontalArea(mountRadius(parent), width, height);
  return {
    ...identity(n),
    type: 'freeformfinset',
    finCount: 1,
    thickness: width,
    crossSection: 'rounded',
    points: [
      [0, 0],
      [rf, height],
      [length - ra, height],
      [length, 0],
    ],
    rotation: num(n, 'angleOffset', 0),
    position: partPosition(n),
    overrideMass: Math.max(0, num(n, 'mass', 0.03)),
    overrideCD: (cd * area) / (Math.PI * rRef * rRef),
    cdBodyMode: 'scaled',
    cdBodyIncludesBase: true,
    cdReferenceRadius: rRef,
  };
}

/** angleOffset brought into (-π, π], as mmrocket-sim's reducePi. */
const reducePi = (a: number): number => {
  let v = a % (2 * Math.PI);
  if (v > Math.PI) v -= 2 * Math.PI;
  if (v <= -Math.PI) v += 2 * Math.PI;
  return v;
};

/** A drag bump as mmrocket-sim flies it: a rail button that guides nothing, at the bump's center, carrying its drag. */
function protuberanceCarrier(n: ComponentNode, rRef: number): ComponentNode {
  const width = num(n, 'width', 0.02);
  const height = num(n, 'height', 0.01);
  const length = num(n, 'length', 0.06);
  const count = Math.max(1, Math.round(num(n, 'count', 1)));
  const cls = n['dragClass'] === 'streamlined' || n['dragClass'] === 'plate' ? n['dragClass'] : 'streamlinedbase';
  const typed = num(n, 'cdFrontal', Number.NaN);
  const area = width * height * count;
  const aRef = Math.PI * rRef * rRef;
  const od = Math.min(0.05, Math.max(0.001, Math.sqrt(Math.max(area, 1e-8))));
  // The carrier sits at the bump's center: a top or absolute offset moves down half the length, a bottom one up.
  const at = partPosition(n);
  const offset =
    at.method === 'top' || at.method === 'absolute'
      ? at.offset + length / 2
      : at.method === 'bottom'
        ? at.offset - length / 2
        : at.offset;
  const carrier: ComponentNode = {
    ...identity(n),
    type: 'railbutton',
    launchGuide: false,
    outerDiameter: od,
    position: { method: at.method, offset },
    angleOffset: reducePi(num(n, 'angleOffset', 0)),
    overrideMass: Math.max(0, num(n, 'mass', 0)),
    cdReferenceRadius: rRef,
  };
  if (typed > 0) return { ...carrier, overrideCD: (typed * area) / aRef };
  if (cls === 'plate') {
    const angle = Math.min(Math.PI / 2, Math.max(0, num(n, 'plateAngle', Math.PI / 4)));
    return { ...carrier, overrideCD: (1.17 * Math.sin(angle) ** 2 * area) / aRef };
  }
  // A streamlined bump has the airframe's own drag per unit of frontal area, its base drag counted when it has one.
  return {
    ...carrier,
    overrideCD: ((cls === 'streamlined' ? 0.311 : 0.354) * area) / aRef,
    cdBodyMode: 'ratio',
    cdBodyRatio: area / aRef,
    cdBodyIncludesBase: cls === 'streamlinedbase',
  };
}

const ATTACHMENTS: ReadonlySet<string> = new Set(['fairing', 'protuberance']);

function hasPart(nodes: unknown): boolean {
  return Array.isArray(nodes) && nodes.some((n) => isNode(n) && (ATTACHMENTS.has(n.type) || hasPart(n.children)));
}

/**
 * The tree as astra builds it: each shroud and drag bump replaced by its carrier. A shroud with no length or height
 * is left out. The same tree when it has neither; anything malformed is left for the factory to refuse.
 */
export function withAttachmentCarriers(tree: RocketTree): RocketTree {
  if (!hasPart(tree.components)) return tree;
  const rRef = referenceRadius(tree.components);
  const lower = (nodes: ComponentNode[], parent: ComponentNode | null): ComponentNode[] =>
    nodes.flatMap((n) => {
      if (!isNode(n)) return [n];
      if (n.type === 'fairing') {
        const c = fairingCarrier(n, parent, rRef);
        return c ? [c] : [];
      }
      if (n.type === 'protuberance') return [protuberanceCarrier(n, rRef)];
      return Array.isArray(n.children) ? [{ ...n, children: lower(n.children, n) }] : [n];
    });
  return { ...tree, components: lower(tree.components, null) };
}
