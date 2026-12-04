// The facade's free motor reads (api/OpenRocketEngine.getMotorStatistics and getMotorSimilarity): a bare thrust curve
// built as curveMotor builds it, through ThrustCurveMotor.Builder.build's checks and computeStatistics, and two such
// curves compared by utils/MotorCorrelation. Every sum and product is in Java's order, so the answers agree to the
// bit; an error carries the Java exception's message.
import type { MotorStatistics } from "../../../web/src/engine/types";
import { equals } from "../mass/math";
import { javaDouble } from "../javaText";

/** ThrustCurveMotor.MAX_THRUST (N). */
const MAX_THRUST = 10.0e6;

/** Motor.MARGINAL_THRUST: the share of peak thrust that bounds the burn. */
const MARGINAL_THRUST = 0.05;

/** ThrustCurveMotor's snap: a pseudo index this close to a sample is the sample. */
const SNAP = 0.0001;

/** Arrays.toString of a double[]. */
const javaArray = (values: readonly number[]): string =>
  `[${values.map(javaDouble).join(", ")}]`;

/** MathUtil.map: the value's place in one range carried to another. */
function map(
  value: number,
  fromMin: number,
  fromMax: number,
  toMin: number,
  toMax: number,
): number {
  if (equals(toMin, toMax)) return toMin;
  if (equals(fromMin, fromMax)) {
    throw new Error(
      "from range is singular and to range is not: " +
        `value=${javaDouble(value)} fromMin=${javaDouble(fromMin)} fromMax=${javaDouble(fromMax)}` +
        `toMin=${javaDouble(toMin)} toMax=${javaDouble(toMax)}`,
    );
  }
  return ((value - fromMin) / (fromMax - fromMin)) * (toMax - toMin) + toMin;
}

/** A ThrustCurveMotor reduced to what these reads use: its samples and the statistics build computes. */
export class ThrustCurve {
  readonly maxThrust: number;
  readonly burnTimeEstimate: number;
  readonly averageThrust: number;
  readonly totalImpulse: number;

  private constructor(
    private readonly time: readonly number[],
    private readonly thrust: readonly number[],
  ) {
    const s = computeStatistics(time, thrust);
    this.maxThrust = s.maxThrust;
    this.burnTimeEstimate = s.burnTimeEstimate;
    this.averageThrust = s.averageThrust;
    this.totalImpulse = s.totalImpulse;
  }

  /**
   * OpenRocketEngine.curveMotor's checks, then ThrustCurveMotor.Builder.build's (its CG points, 0.05 m of a 0.1 m
   * motor weighing 0.1 kg, pass every CG check), then computeStatistics.
   */
  static build(
    name: string,
    times: readonly number[],
    thrusts: readonly number[],
  ): ThrustCurve {
    if (times.length < 2 || thrusts.length !== times.length) {
      throw new Error(
        `motor curve ${name}: times/thrusts must be the same length and at least 2`,
      );
    }
    for (let i = 0; i < times.length; i++) {
      if (
        !Number.isFinite(times[i]) ||
        !Number.isFinite(thrusts[i]) ||
        thrusts[i]! < 0
      ) {
        throw new Error(
          `motor curve ${name}: non-finite or negative sample at ${i}`,
        );
      }
      if (i > 0 && times[i]! < times[i - 1]!) {
        throw new Error(
          `motor curve ${name}: times must be non-decreasing at ${i}`,
        );
      }
    }
    for (let i = 0; i < times.length - 1; i++) {
      if (times[i + 1]! <= times[i]!) {
        throw new Error(
          "Two thrust values for single time point, " +
            `time[${i}]=${javaDouble(times[i]!)}, thrust=${javaDouble(thrusts[i]!)}` +
            `; time[${i + 1}]=${javaDouble(times[i + 1]!)}, thrust=${javaDouble(thrusts[i + 1]!)}`,
        );
      }
    }
    if (!equals(times[0]!, 0))
      throw new Error(`Curve starts at time ${javaDouble(times[0]!)}`);
    for (const t of thrusts) {
      if (t < 0) throw new Error("Negative thrust.");
      if (t > MAX_THRUST || Number.isNaN(t))
        throw new Error(`Invalid thrust ${javaDouble(t)}`);
    }
    return new ThrustCurve([...times], [...thrusts]);
  }

  /**
   * getThrust at each of a rising run of motor times: getPseudoIndex, then interpolateAtIndex. getIndex scans from
   * the first sample at every call; with the times rising, the sample it stops at only moves forward, so the scan
   * resumes where the last one stopped and finds the same index.
   */
  thrustReader(): (motorTime: number) => number {
    const time = this.time;
    const thrust = this.thrust;
    let upper = 0;
    let last = -Infinity;
    return (motorTime) => {
      if (motorTime < last)
        throw new Error("thrustReader reads rising times only");
      last = motorTime;
      if (0 > motorTime) return interpolateAtIndex(thrust, Number.NaN);
      while (upper < time.length && motorTime >= time[upper]!) ++upper;
      const lower = upper === 0 ? 0 : upper - 1;
      return interpolateAtIndex(
        thrust,
        lower + indexFraction(time, motorTime, lower),
      );
    };
  }
}

/** getIndexFraction: the way from the sample to the next, snapped to either end. */
function indexFraction(
  time: readonly number[],
  motorTime: number,
  index: number,
): number {
  const upper = index + 1;
  if (upper === time.length) return 0.0;
  const lowerTime = time[index]!;
  const upperTime = time[upper]!;
  const fraction = (motorTime - lowerTime) / (upperTime - lowerTime);
  if (SNAP > fraction) return 0.0;
  if (1 - SNAP < fraction) return 1.0;
  return fraction;
}

/** interpolateAtIndex; Java's (int) of a NaN index is 0. */
function interpolateAtIndex(
  values: readonly number[],
  pseudoIndex: number,
): number {
  const lowerIndex = Number.isNaN(pseudoIndex) ? 0 : Math.trunc(pseudoIndex);
  const upperIndex = lowerIndex + 1;
  const lowerFrac = pseudoIndex - lowerIndex;
  const upperFrac = 1 - lowerFrac;
  if (SNAP > lowerFrac) return values[lowerIndex]!;
  if (SNAP > upperFrac) return values[upperIndex]!;
  return values[lowerIndex]! * upperFrac + values[upperIndex]! * lowerFrac;
}

/** ThrustCurveMotor.computeStatistics: burn time between the crossings of 5% of peak, the impulse over the whole curve. */
function computeStatistics(time: readonly number[], thrust: readonly number[]) {
  let maxThrust = 0;
  for (const t of thrust) if (t > maxThrust) maxThrust = t;

  const thrustLimit = maxThrust * MARGINAL_THRUST;
  let burnStart: number;
  let burnEnd: number;

  if (thrust[0]! >= thrustLimit) burnStart = time[0]!;
  else {
    let startPos: number;
    for (startPos = 1; startPos < thrust.length; startPos++)
      if (thrust[startPos]! >= thrustLimit) break;
    if (startPos >= thrust.length) {
      throw new Error(
        `Could not compute burn start time, maxThrust=${javaDouble(maxThrust)}` +
          ` limit=${javaDouble(thrustLimit)} thrust=${javaArray(thrust)}`,
      );
    }
    if (equals(thrust[startPos - 1]!, thrust[startPos]!))
      burnStart = (time[startPos - 1]! + time[startPos]!) / 2;
    else {
      burnStart = map(
        thrustLimit,
        thrust[startPos - 1]!,
        thrust[startPos]!,
        time[startPos - 1]!,
        time[startPos]!,
      );
    }
  }

  if (thrust[thrust.length - 1]! >= thrustLimit)
    burnEnd = time[time.length - 1]!;
  else {
    let endPos: number;
    for (endPos = thrust.length - 2; endPos >= 0; endPos--)
      if (thrust[endPos]! >= thrustLimit) break;
    if (endPos < 0) {
      throw new Error(
        `Could not compute burn end time, maxThrust=${javaDouble(maxThrust)}` +
          ` limit=${javaDouble(thrustLimit)} thrust=${javaArray(thrust)}`,
      );
    }
    if (equals(thrust[endPos]!, thrust[endPos + 1]!))
      burnEnd = (time[endPos]! + time[endPos + 1]!) / 2;
    else
      burnEnd = map(
        thrustLimit,
        thrust[endPos]!,
        thrust[endPos + 1]!,
        time[endPos]!,
        time[endPos + 1]!,
      );
  }

  const burnTimeEstimate = Math.max(burnEnd - burnStart, 0);

  let totalImpulse = 0;
  let averageThrust = 0;
  for (let i = 0; i < time.length - 1; i++) {
    const t0 = time[i]!;
    const t1 = time[i + 1]!;
    const f0 = thrust[i]!;
    const f1 = thrust[i + 1]!;

    totalImpulse += ((t1 - t0) * (f0 + f1)) / 2;

    if (t0 < burnStart && t1 > burnStart) {
      const fStart = map(burnStart, t0, t1, f0, f1);
      averageThrust += ((fStart + f1) / 2) * (t1 - burnStart);
    } else if (t0 >= burnStart && t1 <= burnEnd) {
      averageThrust += ((f0 + f1) / 2) * (t1 - t0);
    } else if (t0 < burnEnd && t1 > burnEnd) {
      const fEnd = map(burnEnd, t0, t1, f0, f1);
      averageThrust += ((f0 + fEnd) / 2) * (burnEnd - t0);
    }
  }

  if (burnTimeEstimate > 0) averageThrust /= burnTimeEstimate;
  else averageThrust = 0;

  return { maxThrust, burnTimeEstimate, averageThrust, totalImpulse };
}

/** The facade's num: a non-finite figure is written as JSON null. */
const figure = (v: number): number =>
  Number.isFinite(v) ? v : (null as unknown as number);

/** getMotorStatistics. Throws the facade's error envelope's message for a curve it cannot read. */
export function motorStatistics(
  curve: readonly (readonly [number, number])[],
): MotorStatistics {
  const m = ThrustCurve.build(
    "statistics",
    curve.map((p) => p[0]),
    curve.map((p) => p[1]),
  );
  return {
    burnTime: figure(m.burnTimeEstimate),
    averageThrust: figure(m.averageThrust),
    maxThrust: figure(m.maxThrust),
    totalImpulse: figure(m.totalImpulse),
  };
}

/** MotorCorrelation.diff: the smaller over the larger, 1 when both are zero. */
function diff(a: number, b: number): number {
  const min = Math.min(a, b);
  const max = Math.max(a, b);
  if (equals(max, 0)) return 1.0;
  return min / max;
}

/** MotorCorrelation.crossCorrelation: both curves sampled every 0.01 s over 1000 s. */
function crossCorrelation(m1: ThrustCurve, m2: ThrustCurve): number {
  const thrust1At = m1.thrustReader();
  const thrust2At = m2.thrustReader();
  let auto1 = 0;
  let auto2 = 0;
  let cross = 0;
  for (let t = 0; t < 1000; t += 0.01) {
    const thrust1 = thrust1At(t);
    const thrust2 = thrust2At(t);
    if (thrust1 < 0 || thrust2 < 0) {
      throw new Error(
        `Negative thrust, t1=${javaDouble(thrust1)} t2=${javaDouble(thrust2)}`,
      );
    }
    auto1 += thrust1 * thrust1;
    auto2 += thrust2 * thrust2;
    cross += thrust1 * thrust2;
  }
  const auto = Math.max(auto1, auto2);
  if (equals(auto, 0)) return 1.0;
  return cross / auto;
}

/** getMotorSimilarity: MotorCorrelation.similarity of the two curves, 0 to 1. Throws for a curve it cannot read. */
export function motorSimilarity(
  a: readonly (readonly [number, number])[],
  b: readonly (readonly [number, number])[],
) {
  const m1 = ThrustCurve.build(
    "a",
    a.map((p) => p[0]),
    a.map((p) => p[1]),
  );
  const m2 = ThrustCurve.build(
    "b",
    b.map((p) => p[0]),
    b.map((p) => p[1]),
  );
  let d = crossCorrelation(m1, m2);
  d = Math.min(d, diff(m1.averageThrust, m2.averageThrust));
  d = Math.min(d, 2 * diff(m1.burnTimeEstimate, m2.burnTimeEstimate));
  d = Math.min(d, diff(m1.totalImpulse, m2.totalImpulse));
  return d;
}
