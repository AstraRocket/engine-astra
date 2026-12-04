// A flight's drag and stability lookup tables, read as OpenRocketEngine.lookupOf reads the app's rows: the separator
// detected from the first row (lookupSeparator), then CsvMachAoALookup.parse with its checks and messages, each
// prefixed with the option's name. The kernel builds and interpolates the table (kernel/src/aero/lookup.rs); this
// side only parses it, with java.lang's trim, lower-casing and Double.parseDouble.

/** One parsed row: its Mach number, its angle of attack (degrees, 0 without that column) and its values in order. */
export interface LookupTableRow {
  mach: number;
  aoa: number;
  values: number[];
}

export interface LookupTable {
  hasAoa: boolean;
  rows: LookupTableRow[];
}

/** String.trim: every leading and trailing char at or below U+0020. */
function javaTrim(s: string): string {
  let start = 0;
  let end = s.length;
  while (start < end && s.charCodeAt(start) <= 0x20) start++;
  while (end > start && s.charCodeAt(end - 1) <= 0x20) end--;
  return s.slice(start, end);
}

/** MachAoALookup.normalize: trimmed, lower-cased, with Java's `\s` and underscores removed. */
function normalize(value: string): string {
  return javaTrim(value)
    .toLowerCase()
    .replace(/[ \t\n\v\f\r_]/g, '');
}

/** "Angle of attack" normalized, which names the angle's column as "aoa" does. */
const ANGLE_OF_ATTACK = normalize('angle of attack');

/** A column name as the header and normalizeColumns read it. */
function columnName(value: string): string {
  const name = normalize(value);
  return name === ANGLE_OF_ATTACK ? 'aoa' : name;
}

/** OpenRocketEngine.lookupSeparator: the most frequent of comma, semicolon and tab in the first row, else a comma. */
function lookupSeparator(firstRow: string): string {
  let commas = 0;
  let semicolons = 0;
  let tabs = 0;
  for (const c of firstRow) {
    if (c === ',') commas++;
    else if (c === ';') semicolons++;
    else if (c === '\t') tabs++;
  }
  if (commas >= semicolons && commas >= tabs && commas > 0) return ',';
  if (semicolons >= tabs && semicolons > 0) return ';';
  if (tabs > 0) return '\t';
  return ',';
}

const DECIMAL = /^([+-]?)(?:(NaN|Infinity)|((?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)[fFdD]?)$/;
const HEX = /^([+-]?)0[xX](?:([0-9a-fA-F]+)\.?([0-9a-fA-F]*)|\.([0-9a-fA-F]+))[pP]([+-]?\d+)[fFdD]?$/;

/** x times 2^n, exact for every result a double holds. */
function scaleByPowerOfTwo(x: number, n: number): number {
  while (n > 1000) {
    x *= 2 ** 1000;
    n -= 1000;
  }
  while (n < -1000) {
    x *= 2 ** -1000;
    n += 1000;
  }
  return x * 2 ** n;
}

/** m times 2^e, rounded to the nearest double, ties to even, as Double.parseDouble rounds a hexadecimal literal. */
function binaryToDouble(m: bigint, e: number): number {
  if (m === 0n) return 0;
  const length = m.toString(2).length;
  // The kept bits: 53, fewer where the value falls below the normal range (its last bit can be no finer than 2^-1074).
  const lowest = length - 1 + e - 52;
  const keep = lowest < -1074 ? 53 - (-1074 - lowest) : 53;
  const drop = length - keep;
  if (drop <= 0) return scaleByPowerOfTwo(Number(m), e);
  let q = m >> BigInt(drop);
  const rest = m - (q << BigInt(drop));
  const half = 1n << BigInt(drop - 1);
  if (rest > half || (rest === half && (q & 1n) === 1n)) q += 1n;
  return scaleByPowerOfTwo(Number(q), e + drop);
}

/** Double.parseDouble, or null where it throws NumberFormatException. */
export function javaParseDouble(text: string): number | null {
  const s = javaTrim(text);
  const decimal = DECIMAL.exec(s);
  if (decimal !== null) {
    const negative = decimal[1] === '-';
    const special = decimal[2];
    const value = special === 'NaN' ? Number.NaN : special === 'Infinity' ? Infinity : Number(decimal[3]);
    return negative ? -value : value;
  }
  const hex = HEX.exec(s);
  if (hex === null) return null;
  const whole = hex[2] ?? '';
  const fraction = hex[3] ?? hex[4] ?? '';
  const result = binaryToDouble(BigInt(`0x${whole}${fraction}`), Number(hex[5]) - 4 * fraction.length);
  return hex[1] === '-' ? -result : result;
}

/** CsvMachAoALookup.parse's cell read: the trimmed token as a double, or its error. */
function cell(tokens: string[], index: number, column: string): number {
  if (index >= tokens.length) throw new Error(`Row missing value for column '${column}'`);
  const token = javaTrim(tokens[index]!);
  const value = javaParseDouble(token);
  if (value === null) throw new Error(`Illegal numeric value '${token}' in column '${column}'`);
  return value;
}

/** CsvMachAoALookup.parseHeader: each column's first index, checked for the Mach column and the required ones. */
function parseHeader(line: string, required: readonly string[], separator: string): Map<string, number> {
  const result = new Map<string, number>();
  line.split(separator).forEach((header, i) => {
    const name = columnName(header);
    if (name !== '' && !result.has(name)) result.set(name, i);
  });
  const advice = 'Make sure the column is included and you are using the correct field separator.';
  if (!result.has('mach')) throw new Error(`Lookup table header must contain a 'mach' column. ${advice}`);
  for (const column of required) {
    if (!result.has(columnName(column))) {
      throw new Error(`Lookup table header missing required column '${column}'. ${advice}`);
    }
  }
  return result;
}

/** CsvMachAoALookup.parse over the rows, header first; blank rows and rows starting with # are skipped. */
function parseRows(lines: readonly string[], required: readonly string[], separator: string): LookupTable {
  const columns = [...new Set(required.map(columnName))].filter((c) => c !== 'aoa');
  let header: Map<string, number> | null = null;
  const rows: LookupTableRow[] = [];
  for (const raw of lines) {
    const line = javaTrim(raw);
    if (line === '' || line.startsWith('#')) continue;
    if (header === null) {
      header = parseHeader(line, required, separator);
      continue;
    }
    const tokens = line.split(separator);
    // parseHeader checked that the header names the Mach column and every value column.
    const index = (column: string, names: Map<string, number>): number => names.get(column) ?? tokens.length;
    const names = header;
    const mach = cell(tokens, index('mach', names), 'mach');
    const aoa = names.has('aoa') ? cell(tokens, index('aoa', names), 'aoa') : 0.0;
    const values = columns.map((column) => cell(tokens, index(column, names), column));
    rows.push({ mach, aoa, values });
  }
  if (header === null) throw new Error('Lookup table is missing a header row');
  if (rows.length === 0) throw new Error('No lookup data added');
  return { hasAoa: header.has('aoa'), rows };
}

/** OpenRocketEngine.lookupOf: no rows is no table; a table it cannot read throws, the option's name first. */
export function lookupTable(
  key: 'dragLookup' | 'stabilityLookup',
  lines: readonly string[] | undefined,
  required: readonly string[],
): LookupTable | null {
  if (lines === undefined || lines.length === 0) return null;
  try {
    return parseRows(lines, required, lookupSeparator(lines[0]!));
  } catch (e) {
    throw new Error(`${key}: ${(e as Error).message}`, { cause: e });
  }
}
