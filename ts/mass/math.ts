// OpenRocket's MathUtil (util/MathUtil.java) and the Coordinate arithmetic the mass model uses
// (util/Coordinate.java), with the same operation order so results agree to the last bit.

/** MathUtil.EPSILON: 10 mm^3 in m^3, also the relative tolerance of MathUtil.equals. */
export const EPSILON = 0.00000001;

export const pow2 = (x: number): number => x * x;

export const pow3 = (x: number): number => x * x * x;

/** MathUtil.clamp. */
/** A value the code guarantees where the compiler cannot see why: fails loudly if that stops being true. */
export function must<T>(value: T | null | undefined, what: string): T {
  if (value === null || value === undefined) throw new Error(`Missing ${what}`);
  return value;
}

export function clamp(x: number, min: number, max: number): number {
  if (x < min) return min;
  if (x > max) return max;
  return x;
}

/** MathUtil.min: a NaN second argument is ignored. */
export function mmin(x: number, y: number): number {
  if (Number.isNaN(y)) return x;
  return x < y ? x : y;
}

/** MathUtil.max: a NaN first argument is ignored. */
export function mmax(x: number, y: number): number {
  if (Number.isNaN(x)) return y;
  return x < y ? y : x;
}

/** MathUtil.hypot: deliberately not Math.hypot, which rounds differently. */
export const hypot = (x: number, y: number): number => Math.sqrt(x * x + y * y);

/** MathUtil.safeSqrt: a negative argument gives 0. */
export const safeSqrt = (d: number): number => (d < 0 ? 0 : Math.sqrt(d));

/** MathUtil.equals: relative tolerance, absolute near zero. */
export function equals(a: number, b: number, epsilon = EPSILON): boolean {
  const absb = Math.abs(b);
  if (absb < epsilon / 2) return Math.abs(a) < epsilon / 2;
  return Math.abs(a - b) < epsilon * absb;
}

/** Java's Math.rint: round half to even. */
export function rint(x: number): number {
  if (!Number.isFinite(x)) return x;
  const f = Math.floor(x);
  const diff = x - f;
  if (diff < 0.5) return f;
  if (diff > 0.5) return f + 1;
  return f % 2 === 0 ? f : f + 1;
}

/** MathUtil.reducePi: into [-pi, pi]. */
export function reducePi(x: number): number {
  const d = rint(x / (2 * Math.PI));
  return x - d * 2 * Math.PI;
}

/** util/Coordinate: x along the rocket axis from the nose tip, weight the mass (or a volume or area). */
export class Coord {
  static readonly ZERO = new Coord(0, 0, 0, 0);
  static readonly NaN = new Coord(Number.NaN, Number.NaN, Number.NaN, Number.NaN);

  constructor(
    readonly x: number = 0,
    readonly y: number = 0,
    readonly z: number = 0,
    readonly w: number = 0,
  ) {}

  isNaN(): boolean {
    return Number.isNaN(this.x) || Number.isNaN(this.y) || Number.isNaN(this.z) || Number.isNaN(this.w);
  }

  setX(x: number): Coord {
    return new Coord(x, this.y, this.z, this.w);
  }

  setY(y: number): Coord {
    return new Coord(this.x, y, this.z, this.w);
  }

  setWeight(w: number): Coord {
    return new Coord(this.x, this.y, this.z, w);
  }

  /** Coordinate.add(CoordinateIF): weights add too. */
  add(o: Coord): Coord {
    return new Coord(this.x + o.x, this.y + o.y, this.z + o.z, this.w + o.w);
  }

  /** Coordinate.add(x, y, z): the weight is kept. */
  addXYZ(x: number, y: number, z: number): Coord {
    return new Coord(this.x + x, this.y + y, this.z + z, this.w);
  }

  multiply(m: number): Coord {
    return new Coord(this.x * m, this.y * m, this.z * m, this.w * m);
  }

  /** Coordinate.average: the weighted mean, the weights summed; a near-zero total takes the plain mean. */
  average(o: Coord | null): Coord {
    if (o === null) return this;
    let w1 = this.w + o.w;
    let x1: number;
    let y1: number;
    let z1: number;
    if (Math.abs(w1) < pow2(EPSILON)) {
      x1 = (this.x + o.x) / 2;
      y1 = (this.y + o.y) / 2;
      z1 = (this.z + o.z) / 2;
      w1 = 0;
    } else {
      x1 = (this.x * this.w + o.x * o.w) / w1;
      y1 = (this.y * this.w + o.y * o.w) / w1;
      z1 = (this.z * this.w + o.z * o.w) / w1;
    }
    return new Coord(x1, y1, z1, w1);
  }
}

/** Java's String.hashCode, which keys OpenRocket's analysis rows for motors. */
export function javaStringHash(s: string): number {
  let h = 0;
  for (let i = 0; i < s.length; i++) h = (Math.imul(h, 31) + s.charCodeAt(i)) | 0;
  return h;
}

/** MathUtil.reduce2Pi: into [0, 2 pi). */
export function reduce2Pi(x: number): number {
  const d = Math.floor(x / (2 * Math.PI));
  return x - d * 2 * Math.PI;
}

/** Coordinate.sub: the weight is kept. */
export function sub(a: Coord, b: Coord): Coord {
  return new Coord(a.x - b.x, a.y - b.y, a.z - b.z, a.w);
}

/** Transformation.ANGLE_EPSILON: a smaller rotation is the identity. */
const ANGLE_EPSILON = 0.000000001;

export type Matrix = readonly [
  readonly [number, number, number],
  readonly [number, number, number],
  readonly [number, number, number],
];

const IDENTITY_MATRIX: Matrix = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

/** util/Transformation: a rotation matrix applied before a translation, composed in OpenRocket's order. */
export class Transformation {
  static readonly IDENTITY = new Transformation(IDENTITY_MATRIX, new Coord(0, 0, 0));

  private constructor(
    private readonly rotation: Matrix,
    private readonly translate: Coord,
  ) {}

  /** getTranslationTransform(CoordinateIF): the coordinate itself, weight included, is the translation. */
  static translation(t: Coord): Transformation {
    return new Transformation(IDENTITY_MATRIX, t);
  }

  static rotateX(theta: number): Transformation {
    if (ANGLE_EPSILON > Math.abs(theta)) return Transformation.IDENTITY;
    return new Transformation(
      [
        [1, 0, 0],
        [0, Math.cos(theta), -Math.sin(theta)],
        [0, Math.sin(theta), Math.cos(theta)],
      ],
      new Coord(0, 0, 0),
    );
  }

  static rotateY(theta: number): Transformation {
    if (ANGLE_EPSILON > Math.abs(theta)) return Transformation.IDENTITY;
    return new Transformation(
      [
        [Math.cos(theta), 0, Math.sin(theta)],
        [0, 1, 0],
        [-Math.sin(theta), 0, Math.cos(theta)],
      ],
      new Coord(0, 0, 0),
    );
  }

  getTranslate(): Coord {
    return this.translate;
  }

  /** The rotation's rows. */
  matrix(): Matrix {
    return this.rotation;
  }

  /** The rotation's first row, which takes a local x to the absolute frame. */
  rotationRowX(): readonly [number, number, number] {
    return this.rotation[0];
  }

  /** getXrotation: the roll about the axis. */
  getXrotation(): number {
    const r = this.rotation;
    return Math.atan2((r[2][1] - r[1][2]) / 2.0, (r[1][1] + r[2][2]) / 2.0);
  }

  transform(c: Coord): Coord {
    const r = this.rotation;
    const t = this.translate;
    const x = r[0][0] * c.x + r[0][1] * c.y + r[0][2] * c.z + t.x;
    const y = r[1][0] * c.x + r[1][1] * c.y + r[1][2] * c.z + t.y;
    const z = r[2][0] * c.x + r[2][1] * c.y + r[2][2] * c.z + t.z;
    return new Coord(x, y, z, c.w);
  }

  linearTransform(c: Coord): Coord {
    const r = this.rotation;
    const x = r[0][0] * c.x + r[0][1] * c.y + r[0][2] * c.z;
    const y = r[1][0] * c.x + r[1][1] * c.y + r[1][2] * c.z;
    const z = r[2][0] * c.x + r[2][1] * c.y + r[2][2] * c.z;
    return new Coord(x, y, z, c.w);
  }

  /** applyTransformation: this after other, C(Ax + b) + d. */
  applyTransformation(other: Transformation): Transformation {
    const translate = this.linearTransform(other.translate).add(this.translate);
    const o = other.rotation;
    const row = (i: 0 | 1 | 2): [number, number, number] => {
      const [x, y, z] = this.rotation[i];
      return [
        x * o[0][0] + y * o[1][0] + z * o[2][0],
        x * o[0][1] + y * o[1][1] + z * o[2][1],
        x * o[0][2] + y * o[1][2] + z * o[2][2],
      ];
    };
    return new Transformation([row(0), row(1), row(2)], translate);
  }
}
