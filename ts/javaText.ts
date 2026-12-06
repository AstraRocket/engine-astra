// Numbers as a Java message prints them, so astra's errors read as OpenRocket's do.

/**
 * Double.toString, as a Java message prints a double: plain from 1e-3 up to 1e7, else computerized scientific
 * notation ("1.0E7"); the shortest digits that read back as the value, with at least one after the point.
 */
export function javaDouble(v: number): string {
  if (Number.isNaN(v)) return 'NaN';
  if (!Number.isFinite(v)) return v > 0 ? 'Infinity' : '-Infinity';
  if (v === 0) return Object.is(v, -0) ? '-0.0' : '0.0';
  const abs = Math.abs(v);
  if (abs >= 1e-3 && abs < 1e7) {
    const s = String(v);
    return s.includes('.') ? s : `${s}.0`;
  }
  const [mantissa, exponent] = v.toExponential().split('e') as [string, string];
  return `${mantissa.includes('.') ? mantissa : `${mantissa}.0`}E${exponent.replace('+', '')}`;
}
