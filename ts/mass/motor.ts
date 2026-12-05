// The thrust-curve motor the facade builds from a MotorSpec (OpenRocketEngine.applyMotor and
// motor/ThrustCurveMotor.java): mass and CG come from the curve's CG points, read at a motor time. The kernel reads the
// same samples over a flight (kernel/src/sim/motor/curve.rs).
import type { MotorSpec } from '../../../web/src/engine/types';
import { Coord, equals } from './math';

/** ThrustCurveMotor.MAX_THRUST. */
const MAX_THRUST = 10e6;

export class CurveMotor {
  private constructor(
    readonly designation: string,
    readonly diameter: number,
    readonly length: number,
    private readonly time: readonly number[],
    private readonly thrust: readonly number[],
    private readonly cg: readonly Coord[],
  ) {}

  /** The curve as the kernel reads it: times, thrusts, CG x and masses, one per sample. */
  samples(): { time: readonly number[]; thrust: readonly number[]; cgX: number[]; mass: number[] } {
    return { time: this.time, thrust: this.thrust, cgX: this.cg.map((c) => c.x), mass: this.cg.map((c) => c.w) };
  }

  /** OpenRocketEngine.applyMotor's checks, then ThrustCurveMotor.Builder.build's. */
  static fromSpec(spec: MotorSpec): CurveMotor {
    const { designation, diameter, length, times, thrusts, masses, cgX } = spec;
    const isFinite = Number.isFinite;
    if (times.length < 2 || thrusts.length !== times.length || masses.length !== times.length) {
      throw new Error(
        `motor ${designation}: times/thrusts/masses must be the same length and at least 2 ` +
          `(got ${times.length}/${thrusts.length}/${masses.length})`,
      );
    }
    if (!(diameter > 0) || !(length > 0) || !isFinite(cgX)) {
      throw new Error(`motor ${designation}: diameter/length must be > 0 and cgX finite`);
    }
    for (let i = 0; i < times.length; i++) {
      if (!isFinite(times[i]!) || !isFinite(thrusts[i]!) || !isFinite(masses[i]!) || masses[i]! < 0) {
        throw new Error(`motor ${designation}: non-finite or negative sample at ${i}`);
      }
      if (i > 0 && times[i]! < times[i - 1]!)
        throw new Error(`motor ${designation}: times must be non-decreasing at ${i}`);
    }
    for (let i = 0; i < times.length - 1; i++) {
      if (times[i + 1]! <= times[i]!)
        throw new Error(`Two thrust values for single time point, time[${i}]=${times[i]}`);
    }
    if (!equals(times[0]!, 0)) throw new Error(`Curve starts at time ${times[0]}`);
    for (const t of thrusts) {
      if (t < 0) throw new Error('Negative thrust.');
      if (t > MAX_THRUST || Number.isNaN(t)) throw new Error(`Invalid thrust ${t}`);
    }
    const cg = masses.map((m) => new Coord(cgX, 0, 0, m));
    for (const c of cg) {
      if (c.x < 0) throw new Error(`Invalid CG position ${c.x}: CG is below the start of the motor.`);
      if (c.x > length) throw new Error(`Invalid CG position: ${c.x}: CG is above the end of the motor.`);
    }
    return new CurveMotor(designation, diameter, length, [...times], [...thrusts], cg);
  }

  /** getPseudoIndex: the index of the sample at or before the time, plus the fraction to the next. */
  private getPseudoIndex(motorTime: number): number {
    if (this.time.length === 0 || 0 > motorTime) return Number.NaN;
    const lowerIndex = this.getIndex(motorTime);
    return lowerIndex + this.getIndexFraction(motorTime, lowerIndex);
  }

  private getIndex(motorTime: number): number {
    let lower = 0;
    let upper = 0;
    while (upper < this.time.length && motorTime >= this.time[upper]!) {
      lower = upper;
      ++upper;
    }
    return lower;
  }

  private getIndexFraction(motorTime: number, index: number): number {
    const SNAP_DISTANCE = 0.0001;
    const upper = index + 1;
    if (upper === this.time.length) return 0.0;
    const lowerTime = this.time[index]!;
    const upperTime = this.time[upper]!;
    const indexFraction = (motorTime - lowerTime) / (upperTime - lowerTime);
    if (SNAP_DISTANCE > indexFraction) return 0.0;
    if (1 - SNAP_DISTANCE < indexFraction) return 1.0;
    return indexFraction;
  }

  private interpolateCenterOfMassAtIndex(pseudoIndex: number): Coord {
    const SNAP_TOLERANCE = 0.0001;
    const upperFrac = pseudoIndex % 1;
    const lowerFrac = 1 - upperFrac;
    const lowerIndex = Math.trunc(pseudoIndex);
    const upperIndex = lowerIndex + 1;
    if (SNAP_TOLERANCE > 1 - lowerFrac) return this.cg[lowerIndex]!;
    if (SNAP_TOLERANCE > upperFrac) return this.cg[upperIndex]!;
    return this.cg[lowerIndex]!.multiply(lowerFrac).add(this.cg[upperIndex]!.multiply(upperFrac));
  }

  getTotalMass(motorTime: number): number {
    return this.interpolateCenterOfMassAtIndex(this.getPseudoIndex(motorTime)).w;
  }

  getCMx(motorTime: number): number {
    return this.interpolateCenterOfMassAtIndex(this.getPseudoIndex(motorTime)).x;
  }
}
