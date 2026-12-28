#!/usr/bin/env node
// Records mmrocket-sim's own answers on its Supersonic model, which the MMRocket model of both our engines is held to:
// the drag, CP and CNa of the designs in kernel/tests/designs/cases, their roll, pitch and yaw moments turning, their
// drag with a nozzle's motor burning, and a flight of each design both engines give one mass and CG. It runs the engine mmrocket-sim ships, and writes
// the same file to kernel/tests/mmrocket/aero.json and to engine-java's validation/mmrocket-sim.json.
//   node goldens/mmrocket.mjs
// mmrocket-sim is MMROCKET_SIM when set, else ../../mmrocket-sim, at the commit engine-java's extract/MMROCKET-SIM
// records as reviewed. engine-java is ENGINE_JAVA when set, else ../engine-java, with its engine built in dist/.
import { execFileSync } from 'node:child_process';
import { readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import process from 'node:process';
import { fileURLToPath, pathToFileURL } from 'node:url';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const engineJava = resolve(process.env.ENGINE_JAVA ?? resolve(root, '..', 'engine-java'));
const mmrocketSim = resolve(process.env.MMROCKET_SIM ?? resolve(root, '..', '..', 'mmrocket-sim'));

const reviewed = readFileSync(resolve(engineJava, 'extract', 'MMROCKET-SIM'), 'utf8');
const field = (name) => new RegExp(`^${name}\\s*=\\s*(\\S+)`, 'm').exec(reviewed)?.[1];
const head = execFileSync('git', ['-C', mmrocketSim, 'rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
if (head !== field('ref')) {
  console.error(`mmrocket-sim is at ${head}; engine-java's extract/MMROCKET-SIM reviewed ${field('ref')}`);
  process.exit(1);
}

// The engines read their output sinks once, when they are evaluated.
globalThis.$rt_putStdoutCustom = () => {};
globalThis.$rt_putStderrCustom = () => {};
const load = (path) => import(pathToFileURL(path).href);
const theirs = await load(resolve(mmrocketSim, 'packages/engine/vendor/orkengine.mjs'));
const ours = await load(resolve(engineJava, 'dist/openrocket-engine.mjs'));

/** The numbers JSON cannot hold, back from `{"$num": text}`. */
const decode = (_key, v) => (v && typeof v === 'object' && '$num' in v ? Number(v.$num) : v);

/**
 * The design without what the two OpenRocket versions under the engines read differently, which is not the model's:
 * automatic radii (each tree carries the radius as well), rail buttons, and nozzle exits (a stage total in theirs, per
 * motor in ours; inline_pod_bases.json covers the nozzle).
 */
const shared = (v) => {
  if (Array.isArray(v)) return v.filter((x) => x?.type !== 'railbutton').map(shared);
  if (!v || typeof v !== 'object') return v;
  const kept = Object.entries(v).filter(([key]) => !/Auto$/.test(key) && key !== 'nozzleExitDiameter');
  return Object.fromEntries(kept.map(([key, x]) => [key, shared(x)]));
};

const outside = /^(nosecone|bodytube|transition|\w*finset|launchlug|podset|parallelstage)$/;
const ids = (v) =>
  Array.isArray(v) ? v.flatMap(ids) : [...(outside.test(v.type) ? [v.id] : []), ...ids(v.children ?? [])];

/** Where an engine puts each part in the airflow, and the rocket's length and reference diameter. */
function layout(engine, handle, tree) {
  const info = JSON.parse(engine.getStaticInfo(handle));
  const parts = ids(tree.components).flatMap((id) => {
    const part = JSON.parse(engine.getComponentInfo(handle, id));
    return [part.positionX, part.length];
  });
  return [info.length, info.refDiameter, ...parts];
}
const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i] || Math.abs(x - b[i]) <= 1e-9);

/** The design's motors, without its other calls: the model is set here, and a stage switched off is not mmrocket-sim's. */
const motorCalls = (calls) => calls.filter(([name]) => /^setMotor/.test(name));
function setMotors(engine, handle, calls) {
  for (const [name, id, ...rest] of calls) {
    if (name === 'setMotorIgnitionById') engine.setMotorIgnitionById(handle, id, rest[0], rest[1] ?? 0);
    else {
      const m = rest[0];
      const delay = m.ejectionDelay >= 1e9 ? Infinity : m.ejectionDelay;
      engine.setMotorById(handle, id, m.designation, m.diameter, m.length, m.times, m.thrusts, m.masses, m.cgX, delay);
    }
  }
}

/** A tilted rod in a steady wind, so a flight meets the air at an angle and its damping counts. */
const flight = { rodLength: 1.5, rodAngle: 0.0872664626, windAverage: 3, windStdDeviation: 0, timeStep: 0.05, maxTime: 300 };
const figures = ['maxAltitude', 'maxVelocity', 'timeToApogee'];

/** mmrocket-sim's flight, when both engines give the loaded rocket one mass and CG and it leaves the ground. */
function flown(handle, oursHandle, calls) {
  if (!calls.length) return undefined;
  setMotors(theirs, handle, calls);
  setMotors(ours, oursHandle, calls);
  const [a, b] = [JSON.parse(theirs.getStaticInfo(handle)), JSON.parse(ours.getStaticInfo(oursHandle))];
  if (!(Math.abs(a.mass - b.mass) <= 1e-9 * b.mass && Math.abs(a.cg - b.cg) <= 1e-9)) return undefined;
  const { summary } = JSON.parse(theirs.simulateJson(handle, JSON.stringify(flight)));
  if (!(summary?.maxAltitude > 1)) return undefined;
  return { calls, want: Object.fromEntries(figures.map((key) => [key, summary[key]])) };
}

/**
 * The forces on a turning rocket: angle of attack (rad), then pitch, yaw and roll rate (rad/s), at each Mach number.
 * The slow turn's damping is under the quadratic term's cap and the fast one's over it on most designs. The moments are
 * about a center this far along the rocket.
 */
const turning = {
  machs: [0.3, 0.8, 1.1, 2, 4],
  center: 0.6,
  turns: [
    [0.07, 0.6, -0.4, 5],
    [0.2, 6, 3, -60],
  ],
};
/** getForceSamplesAbout's columns: CN, Cm, Croll, its forcing and damping, and the pitch and yaw damping moments. */
const FORCES = [4, 6, 8, 9, 10, 17, 18];
function turned(handle, length) {
  return turning.turns.map(([aoa, pitch, yaw, roll]) => {
    const args = [turning.machs, aoa, pitch, yaw, roll, turning.center * length, 0];
    return JSON.parse(theirs.getForceSamplesAbout(handle, ...args)).map((row) => FORCES.map((i) => row[i]));
  });
}

/**
 * The stages that can fly a nozzle both engines read alike: a stage's first single motor mount, outside pods and
 * boosters, loaded with one motor as wide as the mount whose exit is half that.
 */
const nozzleMotor = { length: 0.1, times: [0, 0.1, 1, 1.1], thrusts: [0, 50, 50, 0], masses: [0.1, 0.09, 0.05, 0.04] };
function nozzles(tree) {
  const mountIn = (parts) => {
    for (const p of parts ?? []) {
      if (/^(podset|parallelstage)$/.test(p.type)) continue;
      if (p.motorMount && p.id && p.outerRadius > 0 && (!p.cluster || p.cluster === 'single')) return p;
      const inside = mountIn(p.children);
      if (inside) return inside;
    }
    return undefined;
  };
  return tree.components.flatMap((stage) => {
    const mount = stage.type === 'stage' && stage.id ? mountIn(stage.children) : undefined;
    return mount ? [{ stage: stage.id, mount: mount.id, diameter: 2 * mount.outerRadius, exit: mount.outerRadius }] : [];
  });
}

/** mmrocket-sim's drag with those motors burning. */
function burning(tree) {
  const list = nozzles(tree);
  if (!list.length) return undefined;
  const exits = new Map(list.map((n) => [n.stage, n.exit]));
  const components = tree.components.map((s) => (exits.has(s.id) ? { ...s, nozzleExitDiameter: exits.get(s.id) } : s));
  const handle = theirs.buildRocket(JSON.stringify({ ...tree, components }));
  theirs.setRogersModifiedBarrowman(handle, true);
  theirs.setSupersonicAero(handle, true);
  const { powerOn } = JSON.parse(theirs.getDragSweep(handle, JSON.stringify({ ...sweep, aoaDeg: 0 })));
  return { nozzles: list, cd: powerOn.total };
}

const sweep = { machMin: 0.25, machMax: 5, machStep: 0.25 };
const aoaDeg = [0, 4];
const designs = [];
const left = { refused: [], 'another rocket in mmrocket-sim': [] };
const cases = resolve(root, 'kernel/tests/designs/cases');
for (const file of readdirSync(cases).sort()) {
  const { id, input, calls = [] } = JSON.parse(readFileSync(resolve(cases, file), 'utf8'), decode);
  const tree = shared(input.tree);
  theirs.reset();
  ours.reset();
  let handle;
  let oursHandle;
  let layouts;
  try {
    handle = theirs.buildRocket(JSON.stringify(tree));
    oursHandle = ours.buildRocket(JSON.stringify(tree));
    layouts = [layout(theirs, handle, tree), layout(ours, oursHandle, tree)];
  } catch {
    left.refused.push(id);
    continue;
  }
  if (!same(...layouts)) {
    left['another rocket in mmrocket-sim'].push(id);
    continue;
  }
  theirs.setRogersModifiedBarrowman(handle, true);
  theirs.setSupersonicAero(handle, true);
  const answers = aoaDeg.map((aoa) => {
    const s = JSON.parse(theirs.getDragSweep(handle, JSON.stringify({ ...sweep, aoaDeg: aoa })));
    return { aoaDeg: aoa, cd: s.powerOff.total, cp: s.cp, cna: s.cna };
  });
  const stagesOn = !calls.some(([name]) => name === 'setStageActiveById');
  const { length } = JSON.parse(theirs.getStaticInfo(handle));
  const extra = { turned: { center: turning.center * length, forces: turned(handle, length) }, burning: burning(tree) };
  designs.push({ id, tree, answers, ...extra, flight: stagesOn ? flown(handle, oursHandle, motorCalls(calls)) : undefined });
}

// The turning figures our engines are known to differ on, design by design, which both engines' checks except.
const exceptions = JSON.parse(readFileSync(new URL('mmrocket-exceptions.json', import.meta.url), 'utf8'));
const unknown = exceptions.flatMap((e) => e.designs).filter((id) => !designs.some((d) => d.id === id));
if (unknown.length) throw new Error(`mmrocket-exceptions.json names designs with no answers: ${unknown.join(', ')}`);

const rows = designs.map((d) => JSON.stringify(d)).join(',\n');
const from = JSON.stringify({ version: field('version'), ref: head });
const text = `{"mmrocketSim":${from},"exceptions":${JSON.stringify(exceptions)},"sweep":${JSON.stringify(sweep)},"turning":${JSON.stringify(turning)},"nozzleMotor":${JSON.stringify(nozzleMotor)},"flight":${JSON.stringify(flight)},"designs":[\n${rows}\n]}\n`;
for (const out of [
  resolve(root, 'kernel/tests/mmrocket/aero.json'),
  resolve(engineJava, 'validation/mmrocket-sim.json'),
]) {
  writeFileSync(out, text);
  console.log(`${designs.length} designs, ${designs.filter((d) => d.burning).length} with nozzles, ${designs.filter((d) => d.flight).length} flown, written to ${out}`);
}
for (const [why, list] of Object.entries(left)) console.log(`${list.length} left out, ${why}: ${list.join(', ')}`);

// The tail-off mmrocket-sim flies by default since its v0.265 ("sep-linear"): its own arithmetic for every throat and
// exit its nozzle table publishes, from mmrocket-sim's equation probe, and flights of the one-stage designs with a typed
// exit, with and without a throat, when both engines give the loaded rocket one mass and CG. Written to
// kernel/tests/mmrocket/tailoff.json.
const table = JSON.parse(readFileSync(resolve(mmrocketSim, 'packages/app/src/data/nozzles.json'), 'utf8'));
const pairs = [
  ...new Set(
    table.motors
      .filter((m) => m.throatDiameterM > 0 && m.exitDiameterM > 0)
      .map((m) => `${m.throatDiameterM}|${m.exitDiameterM}`),
  ),
]
  .sort()
  .map((k) => k.split('|').map(Number));
const ambients = [101325, 90000, 50000, 12000, 0];
const probe = (throat, exit, thrust, ambient) =>
  JSON.parse(theirs.probePressureThrustTailoff('sep-linear', throat, exit, thrust, ambient), decode);
const probes = [];
for (const [throat, exit] of pairs) {
  const stand = probe(throat, exit, 1e9, 101325).sepThrustStand;
  const scale = Number.isFinite(stand) && stand > 0 ? stand : 10;
  for (const share of [0, 0.25, 0.5, 0.999, 1.5]) {
    for (const ambient of ambients) {
      const thrust = share * scale;
      const p = probe(throat, exit, thrust, ambient);
      probes.push([throat, exit, thrust, ambient, p.fade, p.relief]);
    }
  }
}

/** A motor with a gradual tail-off, so the fade has a burn's end to act on. */
const tailoffMotor = {
  length: 0.1,
  times: [0, 0.05, 0.3, 1, 1.6, 2, 2.2],
  thrusts: [0, 60, 50, 45, 20, 5, 0],
  masses: [0.1, 0.098, 0.09, 0.07, 0.055, 0.051, 0.05],
};
const tailoffFlights = [];
for (const d of designs) {
  const list = nozzles(d.tree);
  if (d.tree.components.length !== 1 || list.length !== 1) continue;
  const [n] = list;
  const throat = n.exit / 3;
  const fly = (withThroat) => {
    const tree = structuredClone(d.tree);
    tree.components[0].nozzleExitDiameter = n.exit;
    if (withThroat) {
      const mark = (parts) =>
        (parts ?? []).forEach((p) => {
          if (p.id === n.mount) Object.assign(p, { nozzleCopyExitDiameter: n.exit, nozzleThroatDiameter: throat });
          mark(p.children);
        });
      mark(tree.components);
    }
    const m = tailoffMotor;
    theirs.reset();
    const handle = theirs.buildRocket(JSON.stringify(tree));
    theirs.setRogersModifiedBarrowman(handle, true);
    theirs.setSupersonicAero(handle, true);
    theirs.setMotorById(handle, n.mount, 'T', n.diameter, m.length, m.times, m.thrusts, m.masses, m.length / 2, 5);
    ours.reset();
    const oursHandle = ours.buildRocket(JSON.stringify(tree));
    ours.setMotorById(oursHandle, n.mount, 'T', n.diameter, m.length, m.times, m.thrusts, m.masses, m.length / 2, 5);
    const [a, b] = [JSON.parse(theirs.getStaticInfo(handle)), JSON.parse(ours.getStaticInfo(oursHandle))];
    if (!(Math.abs(a.mass - b.mass) <= 1e-9 * b.mass && Math.abs(a.cg - b.cg) <= 1e-9)) return undefined;
    const { summary } = JSON.parse(theirs.simulateJson(handle, JSON.stringify(flight)));
    return Object.fromEntries(figures.map((key) => [key, summary[key]]));
  };
  const [without, withThroat] = [fly(false), fly(true)];
  if (!(without?.maxAltitude > 1) || !withThroat) continue;
  tailoffFlights.push({ id: d.id, tree: d.tree, nozzle: { ...n, throat }, without, withThroat });
}
const tailoffOut = resolve(root, 'kernel/tests/mmrocket/tailoff.json');
writeFileSync(
  tailoffOut,
  `{"mmrocketSim":${from},"motor":${JSON.stringify(tailoffMotor)},"flight":${JSON.stringify(flight)},` +
    `"probes":[\n${probes.map((p) => JSON.stringify(p)).join(',\n')}\n],` +
    `"flights":[\n${tailoffFlights.map((f) => JSON.stringify(f)).join(',\n')}\n]}\n`,
);
console.log(`${pairs.length} throats and exits, ${probes.length} probes, ${tailoffFlights.length} flights, written to ${tailoffOut}`);
