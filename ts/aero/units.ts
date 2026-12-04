// OpenRocket's units as its texts print them (unit/Unit, GeneralUnit, InchUnit, DegreeUnit): lengths as the geometry
// check compares them, in the unit the user chose, where two lengths are "the same" when their texts are, so the unit
// decides which steps and gaps are reported; and the speeds and angles a flight's warnings print, in the default
// units, which reach the app as OpenRocket writes them.

/** UnitGroup.UNITS_LENGTH: the symbols setLengthUnit accepts. */
const LENGTH_UNITS: Readonly<Record<string, { multiplier: number; inch?: boolean }>> = {
  mm: { multiplier: 0.001 },
  cm: { multiplier: 0.01 },
  m: { multiplier: 1 },
  in: { multiplier: 0.0254, inch: true },
  ft: { multiplier: 0.3048 },
};

/** The fractional-inch unit OpenRocket also accepts (FractionalUnit: 64ths of an inch, labeled "in"). */
export const FRACTIONAL_INCH = 'in/64';

/** setLengthUnit: a symbol OpenRocket does not know leaves the unit as it was. */
export function isLengthUnit(symbol: string): boolean {
  return symbol in LENGTH_UNITS || symbol === FRACTIONAL_INCH;
}

/** Java's Math.rint: round half to even. */
function rint(x: number): number {
  const f = Math.floor(x);
  const diff = x - f;
  if (diff < 0.5) return f;
  if (diff > 0.5) return f + 1;
  return f % 2 === 0 ? f : f + 1;
}

/**
 * DecimalFormat with HALF_EVEN rounding to `decimals` places. A tie is only possible for a value with few binary
 * fraction bits, where the scaled value is exact, so it is detected there and rounded to even.
 */
function formatHalfEven(value: number, decimals: number, trim: boolean): string {
  const scale = 10 ** decimals;
  const scaled = Math.abs(value) * scale;
  let digits: string;
  if (Number.isInteger(scaled * 2) && !Number.isInteger(scaled)) {
    digits = (rint(scaled) / scale).toFixed(decimals);
  } else {
    digits = Math.abs(value).toFixed(decimals);
  }
  if (trim && decimals > 0) digits = digits.replace(/0{1,2}$/, '').replace(/\.$/, '.0');
  const negative = value < 0 || Object.is(value, -0);
  return negative ? `-${digits}` : digits;
}

/** Unit.roundForDecimalFormat, or InchUnit's three places. */
function roundForDecimalFormat(val: number, inch: boolean): number {
  if (inch) return rint(val * 1000.0) / 1000.0;
  const sign = Math.sign(val);
  val = Math.abs(val);
  let mul = 1.0;
  while (val < 100 && mul < 1000) {
    mul *= 10;
    val *= 10;
  }
  return (rint(val) / mul) * sign;
}

/** Unit.toString(value): "#" from 100 up, "0" near zero, else "0.0##" of the rounded value. */
function unitToString(value: number, multiplier: number, inch: boolean): string {
  if (Number.isNaN(value)) return 'N/A';
  let val = value / multiplier;
  if (Math.abs(val) > 1.0e6) {
    const exponent = Math.floor(Math.log10(Math.abs(val)));
    return `${formatHalfEven(val / 10 ** exponent, 2, false)}E${exponent}`;
  }
  if (Math.abs(val) >= 100) return formatHalfEven(val, 0, false);
  if (Math.abs(val) <= 0.0005) return '0';
  val = roundForDecimalFormat(val, inch);
  if (Math.abs(val - Math.floor(val)) < 0.0001) return formatHalfEven(val, 0, false);
  return formatHalfEven(val, 3, true);
}

const SUPERSCRIPT = '⁰¹²³⁴⁵⁶⁷⁸⁹';
const SUBSCRIPT = '₀₁₂₃₄₅₆₇₈₉';

/** FractionalUnit's numeratorString and denominatorString: the digits as superscripts or subscripts. */
function digitsIn(value: number, set: string): string {
  if (value === 0) return '0';
  let rep = '';
  for (let v = value; v > 0; v = Math.trunc(v / 10)) rep = set[v % 10]! + rep;
  return rep;
}

/** DecimalFormat("#") with HALF_EVEN rounding: a whole number, its sign kept even for zero. */
function wholeText(value: number): string {
  const digits = rint(Math.abs(value)).toFixed(0);
  return value < 0 || Object.is(value, -0) ? `-${digits}` : digits;
}

/**
 * FractionalUnit.toString for 64ths of an inch: the value rounded to the nearest 64th (Math.IEEEremainder, ties to
 * even), written as a whole number and a reduced fraction. A 64th is within the unit's own tolerance of any value, so
 * its decimal form is never taken.
 */
function fractionalInchText(value: number): string {
  const correctVal = value / 0.0254;
  const fractionValue = 1.0 / 64;
  const val = correctVal - (correctVal - rint(correctVal * 64) / 64);
  const sign = Math.sign(val);
  let posValue = sign * val;
  const intPart = Math.floor(posValue);
  let frac = rint((posValue - intPart) / fractionValue);
  let fracBase = 64;
  while (frac > 0 && fracBase > 2 && frac % 2 === 0) {
    frac /= 2.0;
    fracBase /= 2.0;
  }
  posValue *= sign;
  // Chars.FRACTION, the fraction slash.
  const fraction = `${digitsIn(frac, SUPERSCRIPT)}⁄${digitsIn(fracBase, SUBSCRIPT)}`;
  if (frac === 0.0) return wholeText(posValue);
  if (intPart === 0.0) return `${sign < 0 ? '-' : ''}${fraction}`;
  return `${wholeText(sign * intPart)} ${fraction}`;
}

/** Unit.toStringUnit in the given length unit. */
export function lengthText(symbol: string, value: number): string {
  if (symbol === FRACTIONAL_INCH) return Number.isNaN(value) ? 'N/A' : `${fractionalInchText(value)} in`;
  const unit = LENGTH_UNITS[symbol];
  if (unit === undefined) throw new Error(`Unknown length unit '${symbol}'`);
  if (Number.isNaN(value)) return 'N/A';
  return `${unitToString(value, unit.multiplier, unit.inch === true)} ${symbol}`;
}

/** UNITS_VELOCITY's default unit, m/s, as toStringUnit prints a speed. */
export function velocityText(value: number): string {
  if (Number.isNaN(value)) return 'N/A';
  return `${unitToString(value, 1, false)} m/s`;
}

/** UNITS_ANGLE's default unit, DegreeUnit: DecimalFormat("0.#") of the degrees, the sign with no space before it. */
export function degreeText(rad: number): string {
  if (Number.isNaN(rad)) return 'N/A';
  return `${formatHalfEven(rad / (Math.PI / 180.0), 1, false).replace(/\.0$/, '')}°`;
}
