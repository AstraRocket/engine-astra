// The aero sweep (OpenRocketEngine.getAeroSweep): the facade's option handling and Mach list, the kernel's sweep of
// the compiled model, and the result in the facade's shape: whole-rocket CP, CNa and drag power off and on, and each
// part's drag, roll and CP per Mach number. Non-finite cells are null, as the facade's JSON writes them.
import type { AeroSweep, AeroSweepOptions } from '../../../web/src/engine/types';
import { BodyTube, NoseCone, Transition } from '../mass/body';
import type { Rocket, RocketComponent } from '../mass/component';
import { LaunchLug, RailButton } from '../mass/external';
import { EllipticalFinSet, FreeformFinSet, TrapezoidFinSet, TubeFinSet } from '../mass/finSet';
import type { AstraKernel, SweepPointInput } from '../kernel';
import { compileAero, type AeroOptions } from './compile';

/** OpenRocketEngine.MAX_SWEEP_POINTS. */
const MAX_SWEEP_POINTS = 20000;
/** ComponentFactory.MAX_MAGNITUDE. */
const MAX_MAGNITUDE = 1e6;

/** Math.toRadians and toDegrees as java.lang.Math defines them. */
const DEGREES_TO_RADIANS = 0.017453292519943295;
const RADIANS_TO_DEGREES = 57.29577951308232;
export const toRadians = (deg: number): number => deg * DEGREES_TO_RADIANS;
export const toDegrees = (rad: number): number => rad * RADIANS_TO_DEGREES;

/** A number as the facade reads it from JSON: anything non-finite was written as null, so the default applies. */
const jsonDouble = (v: unknown, fallback: number): number =>
  typeof v === 'number' && Number.isFinite(v) ? v : fallback;

/** The facade writes NaN and infinity as JSON null; the app's types carry them as numbers. */
const cell = (v: number): number => (Number.isFinite(v) ? v : (null as unknown as number));
const cells = (vs: number[]): number[] => vs.map(cell);

/** getClass().getSimpleName() of the parts a sweep reports. */
function typeName(c: RocketComponent): string {
  if (c instanceof NoseCone) return 'NoseCone';
  if (c instanceof Transition) return 'Transition';
  if (c instanceof BodyTube) return 'BodyTube';
  if (c instanceof TrapezoidFinSet) return 'TrapezoidFinSet';
  if (c instanceof EllipticalFinSet) return 'EllipticalFinSet';
  if (c instanceof FreeformFinSet) return 'FreeformFinSet';
  if (c instanceof TubeFinSet) return 'TubeFinSet';
  if (c instanceof LaunchLug) return 'LaunchLug';
  if (c instanceof RailButton) return 'RailButton';
  return '';
}

/** getAeroSweepImpl's options: defaults, checks and the Mach list. */
function sweepPoints(options: AeroSweepOptions): SweepPointInput[] {
  const machMin = jsonDouble(options.machMin, 0.05);
  const machMax = jsonDouble(options.machMax, 3.0);
  let machStep = jsonDouble(options.machStep, 0.05);
  if (Number.isNaN(machStep) || machStep <= 0) machStep = 0.05;
  if (!Number.isFinite(machMin) || !Number.isFinite(machMax) || machMax < machMin) {
    throw new Error(`aero sweep needs finite machMin <= machMax (got ${machMin}..${machMax})`);
  }
  const quotient = (machMax - machMin) / machStep;
  if (!Number.isFinite(quotient) || quotient > MAX_SWEEP_POINTS) {
    throw new Error(
      `aero sweep of ${machMin}..${machMax} step ${machStep} needs about ${quotient} points, over the ${MAX_SWEEP_POINTS} limit`,
    );
  }
  const n = Math.floor(quotient) + 1;
  if (n > MAX_SWEEP_POINTS) {
    throw new Error(
      `aero sweep of ${machMin}..${machMax} step ${machStep} needs ${n} points, over the ${MAX_SWEEP_POINTS} limit`,
    );
  }
  let maMach: number[] | null = null;
  let maAlt: number[] | null = null;
  const rows = options.machAlt as unknown;
  if (rows !== undefined && rows !== null && !Array.isArray(rows)) {
    throw new Error("'machAlt' should be a list of [mach, altitude] rows");
  }
  if (Array.isArray(rows) && rows.length > 0) {
    const machs: number[] = [];
    const altitudes: number[] = [];
    maMach = machs;
    maAlt = altitudes;
    rows.forEach((row: unknown, i) => {
      const ok =
        Array.isArray(row) &&
        row.length >= 2 &&
        typeof row[0] === 'number' &&
        Number.isFinite(row[0]) &&
        typeof row[1] === 'number' &&
        Number.isFinite(row[1]);
      if (!ok) throw new Error(`'machAlt' row ${i} should be [mach, altitude] numbers`);
      machs.push((row as number[])[0]!);
      altitudes.push((row as number[])[1]!);
    });
  }
  const points: SweepPointInput[] = [];
  for (let i = 0; i < n; i++) {
    const mach = machMin + i * machStep;
    let altitude: number | null = null;
    if (maMach !== null && maAlt !== null) {
      const last = maMach.length - 1;
      if (mach <= maMach[0]!) altitude = maAlt[0]!;
      else if (mach >= maMach[last]!) altitude = maAlt[last]!;
      else {
        let j = 1;
        while (maMach[j]! < mach) j++;
        const t = (mach - maMach[j - 1]!) / (maMach[j]! - maMach[j - 1]!);
        altitude = maAlt[j - 1]! + t * (maAlt[j]! - maAlt[j - 1]!);
      }
    }
    points.push({ mach, altitude });
  }
  return points;
}

/** The facade's angle checks: degrees in, finite and within the magnitude limit. */
export function finiteArg(what: string, v: number): number {
  if (!Number.isFinite(v) || Math.abs(v) > MAX_MAGNITUDE) {
    throw new Error(`${what} must be a finite number within +/-${MAX_MAGNITUDE} (got ${v})`);
  }
  return v;
}

/** OpenRocketEngine.getAeroSweep. `keyOf` names a part the way the design's other reads do. */
export function aeroSweep(
  rocket: Rocket,
  kernel: AstraKernel,
  refLength: number,
  aero: AeroOptions,
  options: AeroSweepOptions,
  keyOf: (c: RocketComponent, index: number) => string,
): AeroSweep {
  const aoa = toRadians(jsonDouble(options.aoaDeg, 0));
  const theta = toRadians(jsonDouble(options.thetaDeg, 0));
  const rollRate = jsonDouble(options.rollRate, 0);
  const points = sweepPoints(options);
  const compiled = compileAero(rocket, refLength, aero, points[0]?.mach ?? 0);
  const out = kernel.aeroSweep(compiled.model, compiled.parts.length, points, aoa, theta, rollRate);

  const n = points.length;
  let nonFinite = 0;
  const count = (...vs: number[]) => {
    for (const v of vs) if (!Number.isFinite(v)) nonFinite++;
  };
  interface Series {
    cd: number[];
    cdInstance: number[];
    friction: number[];
    pressure: number[];
    base: number[];
    rollForce: number[];
    rollDamp: number[];
    cna: number[];
    cpMoment: number[];
  }
  const zeros = () => new Array<number>(n).fill(0);
  const rows: { index: number; key: string; series: Series }[] = [];
  compiled.parts.forEach((p, index) => {
    if (!p.aerodynamic) return;
    rows.push({
      index,
      key: keyOf(p.component, index),
      series: {
        cd: zeros(),
        cdInstance: zeros(),
        friction: zeros(),
        pressure: zeros(),
        base: zeros(),
        rollForce: zeros(),
        rollDamp: zeros(),
        cna: zeros(),
        cpMoment: zeros(),
      },
    });
  });
  // Each series starts at 0 and adds the point's value, as the facade's do.
  for (let i = 0; i < n; i++) {
    for (const r of rows) {
      const f = out.parts[i]![r.index]!;
      count(f.cdTotal, f.cd, f.friction, f.pressure, f.base, f.rollForce, f.rollDamp);
      count(f.cna, f.cp);
      const s = r.series;
      s.cd[i]! += f.cdTotal;
      s.cdInstance[i]! += f.cd;
      s.friction[i]! += f.friction;
      s.pressure[i]! += f.pressure;
      s.base[i]! += f.base;
      s.rollForce[i]! += f.rollForce;
      s.rollDamp[i]! += f.rollDamp;
      s.cna[i]! += f.cna;
      s.cpMoment[i]! += f.cp * f.cna;
    }
  }
  const components: AeroSweep['components'] = rows.map((r) => {
    const c = compiled.parts[r.index]!.component;
    const s = r.series;
    return {
      key: r.key,
      name: c.getName(),
      cd: cells(s.cd),
      cdInstance: cells(s.cdInstance),
      instances: c.getInstanceCount(),
      type: typeName(c),
      friction: cells(s.friction),
      pressure: cells(s.pressure),
      base: cells(s.base),
      rollForce: cells(s.rollForce),
      rollDamp: cells(s.rollDamp),
      cna: cells(s.cna),
      cp: cells(s.cna.map((w, i) => (w !== 0 ? s.cpMoment[i]! / w : 0))),
    };
  });
  const p = out.points;
  return {
    machs: cells(points.map((x) => x.mach)),
    hasNozzle: compiled.hasNozzle,
    nonFinite,
    cp: cells(p.map((x) => x.cp)),
    cna: cells(p.map((x) => x.cna)),
    powerOff: {
      total: cells(p.map((x) => x.offTotal)),
      friction: cells(p.map((x) => x.offFriction)),
      pressure: cells(p.map((x) => x.offPressure)),
      base: cells(p.map((x) => x.offBase)),
    },
    powerOn: {
      total: cells(p.map((x) => x.onTotal)),
      friction: cells(p.map((x) => x.onFriction)),
      pressure: cells(p.map((x) => x.onPressure)),
      base: cells(p.map((x) => x.onBase)),
    },
    components,
  };
}
