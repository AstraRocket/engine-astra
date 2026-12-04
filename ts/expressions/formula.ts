// A custom expression's formula as OpenRocket reads it (CustomExpression's ExpressionBuilder, the exp4j that OpenRocket
// carries): the text with each unary sign marked, its tokens, and the postfix order the operator stack gives them,
// which the kernel calculates during the flight (kernel/src/sim/expressions.rs) once expressions.ts has compiled it into
// ops. astra writes its own parser; what follows is the behavior a formula must meet, OpenRocket's quirks included,
// since a formula OpenRocket accepts must be accepted and one it refuses refused:
//
// - Whitespace goes before anything is read, so `1 2` is the number 12. A `+` or `-` first in the formula or right
//   after `(` or another operator is a sign: `+` is dropped and `-` negates. Any other `-` subtracts, so ` -1` and
//   `[-1]` subtract from nothing and do not compute.
// - Precedence: `+ -` 1, `* / %` 2, `^` 3 (right to left), a negating `-` 4 (right to left), so `-2^2` is 4.
// - `( [ {` all open and `) ] }` all close, any one any other.
// - A built-in function (abs and the rest) leaves the operator stack at the next operator; mean, lclip and the other
//   functions OpenRocket adds do not, so they apply to everything up to their closing bracket: `lclip(h,5)+1` is
//   lclip(h, 5+1).
// - Names are letters, digits, `_` and `$`, starting with no digit; a number is digits and `.`, read as Java's
//   Double.parseDouble reads it.
// - Any check that throws in Java (an empty operator stack, a bracket left in the postfix order, a number Java cannot
//   read) is a FormulaError here, or a formula that does not compute.
import {
  CUSTOM_BINF,
  CUSTOM_LCLIP,
  CUSTOM_MAX,
  CUSTOM_MEAN,
  CUSTOM_MIN,
  CUSTOM_RMS,
  CUSTOM_STDEV,
  CUSTOM_TNEAR,
  CUSTOM_TRAPZ,
  CUSTOM_UCLIP,
  CUSTOM_VAR,
  FUNCTION_ABS,
  FUNCTION_ACOS,
  FUNCTION_ASIN,
  FUNCTION_ATAN,
  FUNCTION_CBRT,
  FUNCTION_CEIL,
  FUNCTION_COS,
  FUNCTION_COSH,
  FUNCTION_EXP,
  FUNCTION_EXPM1,
  FUNCTION_FLOOR,
  FUNCTION_LOG,
  FUNCTION_LOG10,
  FUNCTION_RANDOM,
  FUNCTION_ROUND,
  FUNCTION_SIN,
  FUNCTION_SINH,
  FUNCTION_SQRT,
  FUNCTION_TAN,
  FUNCTION_TANH,
  OP_ADD,
  OP_DIVIDE,
  OP_MODULO,
  OP_MULTIPLY,
  OP_NEGATE,
  OP_POWER,
  OP_SUBTRACT,
} from '../layout.generated';

/** Why a formula does not build: whatever Java throws there. */
export class FormulaError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'FormulaError';
  }
}

const emptyStack = (): FormulaError => new FormulaError('empty stack');

type Operator = '+' | '-' | '*' | '/' | '%' | '^' | '#';

/** FunctionToken's functions, by the upper-case name a formula may write in any case, and the kernel's code for each. */
const FUNCTIONS = {
  ABS: FUNCTION_ABS,
  ACOS: FUNCTION_ACOS,
  ASIN: FUNCTION_ASIN,
  ATAN: FUNCTION_ATAN,
  CBRT: FUNCTION_CBRT,
  CEIL: FUNCTION_CEIL,
  COS: FUNCTION_COS,
  COSH: FUNCTION_COSH,
  EXP: FUNCTION_EXP,
  EXPM1: FUNCTION_EXPM1,
  FLOOR: FUNCTION_FLOOR,
  ROUND: FUNCTION_ROUND,
  RANDOM: FUNCTION_RANDOM,
  LOG: FUNCTION_LOG,
  SIN: FUNCTION_SIN,
  SINH: FUNCTION_SINH,
  SQRT: FUNCTION_SQRT,
  TAN: FUNCTION_TAN,
  TANH: FUNCTION_TANH,
  LOG10: FUNCTION_LOG10,
} as const;
type FunctionName = keyof typeof FUNCTIONS;

/** Functions.getAllFunction: OpenRocket's own, named exactly, how many arguments each takes, and the kernel's code. */
const CUSTOM_FUNCTIONS: Readonly<Record<string, readonly [argc: number, code: number]>> = {
  mean: [1, CUSTOM_MEAN],
  min: [1, CUSTOM_MIN],
  max: [1, CUSTOM_MAX],
  var: [1, CUSTOM_VAR],
  stdev: [1, CUSTOM_STDEV],
  rms: [1, CUSTOM_RMS],
  lclip: [2, CUSTOM_LCLIP],
  uclip: [2, CUSTOM_UCLIP],
  binf: [3, CUSTOM_BINF],
  trapz: [1, CUSTOM_TRAPZ],
  tnear: [2, CUSTOM_TNEAR],
};

/** OperatorToken's operations by the kernel's code. */
export const OPERATOR_CODES: Readonly<Record<Operator, number>> = {
  '+': OP_ADD,
  '-': OP_SUBTRACT,
  '*': OP_MULTIPLY,
  '/': OP_DIVIDE,
  '%': OP_MODULO,
  '^': OP_POWER,
  '#': OP_NEGATE,
};

/** A function token's code in the kernel (FUNCTION_*). */
export const functionCode = (fn: FunctionName): number => FUNCTIONS[fn];

/** Tokenizer's names that no variable may take, compared in lower case: FunctionToken's less round, random, log10. */
const RESERVED_NAMES = new Set([
  'abs',
  'acos',
  'asin',
  'atan',
  'cbrt',
  'ceil',
  'cos',
  'cosh',
  'exp',
  'expm1',
  'floor',
  'log',
  'sin',
  'sinh',
  'sqrt',
  'tan',
  'tanh',
]);

export type Token =
  | { kind: 'number'; value: number }
  | { kind: 'variable'; name: string }
  | { kind: 'function'; fn: FunctionName }
  | { kind: 'custom'; name: string; argc: number; code: number }
  | { kind: 'operator'; op: Operator }
  | { kind: 'bracket'; open: boolean }
  | { kind: 'separator' };

/** Java's Character tests on one UTF-16 unit. */
const LETTER = /^\p{L}$/u;
const DIGIT = /^\p{Nd}$/u;
const isLetter = (c: string): boolean => LETTER.test(c);
const isDigit = (c: string): boolean => DIGIT.test(c);
/** Character.isWhitespace: the Unicode separators but the no-break spaces, and the ASCII controls Java names. */
const SEPARATOR = /^[\p{Zs}\p{Zl}\p{Zp}]$/u;
/** The ASCII controls Java counts: tab, line feed, vertical tab, form feed, carriage return, and 0x1c to 0x1f. */
const isControlSpace = (code: number): boolean => (code >= 0x09 && code <= 0x0d) || (code >= 0x1c && code <= 0x1f);
/** U+00A0, U+2007 and U+202F. */
const NO_BREAK = [0xa0, 0x2007, 0x202f];
const isWhitespace = (c: string): boolean =>
  isControlSpace(c.charCodeAt(0)) || (SEPARATOR.test(c) && !NO_BREAK.includes(c.charCodeAt(0)));
const isOperator = (c: string): c is Operator => '+-*/%^#'.includes(c) && c.length === 1;

/** Java's String.trim: the characters at or below a space, from both ends. */
export function javaTrim(s: string): string {
  let start = 0;
  let end = s.length;
  while (start < end && s.charCodeAt(start) <= 0x20) start++;
  while (end > start && s.charCodeAt(end - 1) <= 0x20) end--;
  return s.slice(start, end);
}

/** Java's String.equalsIgnoreCase, one UTF-16 unit at a time. */
export function javaEqualsIgnoreCase(a: string, b: string): boolean {
  if (a.length !== b.length) return false;
  const upper = (c: string): string => {
    const u = c.toUpperCase();
    return u.length === 1 ? u : c;
  };
  const lower = (c: string): string => {
    const l = c.toLowerCase();
    return l.length === 1 ? l : c;
  };
  for (let i = 0; i < a.length; i++) {
    const x = a[i]!;
    const y = b[i]!;
    if (x === y) continue;
    const ux = upper(x);
    const uy = upper(y);
    if (ux === uy || lower(ux) === lower(uy)) continue;
    return false;
  }
  return true;
}

/** InfixTranslator.substituteUnaryOperators: whitespace out, a `+` sign dropped, a `-` sign marked `#`. */
function markSigns(text: string): string {
  let out = '';
  for (let i = 0; i < text.length; i++) {
    const c = text[i]!;
    const last = out.length > 0 ? out[out.length - 1]! : ' ';
    const binary = i > 0 && last !== '(' && !isOperator(last);
    if (c === '+') {
      if (binary) out += c;
    } else if (c === '-') {
      out += binary ? '-' : '#';
    } else if (!isWhitespace(c)) {
      out += c;
    }
  }
  return out;
}

/** Double.parseDouble on a run of digits and points: ASCII digits with at most one point, and at least one digit. */
function parseNumber(text: string): number {
  if (!/^(?:\d+\.?\d*|\.\d+)$/.test(text)) throw new FormulaError(`For input string: "${text}"`);
  return Number(text);
}

/** Tokenizer.tokenize over the marked text: each name a variable, then a function, then one of OpenRocket's own. */
function tokenize(text: string, variables: ReadonlySet<string>): Token[] {
  const tokens: Token[] = [];
  for (let i = 0; i < text.length; i++) {
    const c = text[i]!;
    if (c === ' ') continue;
    if (isDigit(c) || c === '.') {
      let end = i + 1;
      while (end < text.length && (isDigit(text[end]!) || text[end] === '.')) end++;
      tokens.push({ kind: 'number', value: parseNumber(text.slice(i, end)) });
      i = end - 1;
    } else if (isLetter(c) || c === '_' || c === '$') {
      let end = i + 1;
      while (end < text.length) {
        const d = text[end]!;
        if (!(isLetter(d) || isDigit(d) || d === '_' || d === '$')) break;
        end++;
      }
      const name = text.slice(i, end);
      const upper = name.toUpperCase();
      if (variables.has(name)) tokens.push({ kind: 'variable', name });
      else if (Object.hasOwn(FUNCTIONS, upper)) tokens.push({ kind: 'function', fn: upper as FunctionName });
      else if (Object.hasOwn(CUSTOM_FUNCTIONS, name)) {
        const [argc, code] = CUSTOM_FUNCTIONS[name]!;
        tokens.push({ kind: 'custom', name, argc, code });
      } else throw new FormulaError(`Unable to parse character at position ${i}: '${c}'`);
      i = end - 1;
    } else if (c === ',') {
      tokens.push({ kind: 'separator' });
    } else if (isOperator(c)) {
      tokens.push({ kind: 'operator', op: c });
    } else if ('([{'.includes(c)) {
      tokens.push({ kind: 'bracket', open: true });
    } else if (')]}'.includes(c)) {
      tokens.push({ kind: 'bracket', open: false });
    } else {
      throw new FormulaError(`Unable to parse character at position ${i}: '${c}'`);
    }
  }
  return tokens;
}

/** OperatorToken.Operation's precedence and whether it groups left to right. */
const PRECEDENCE: Readonly<Record<Operator, [number, boolean]>> = {
  '+': [1, true],
  '-': [1, true],
  '*': [2, true],
  '/': [2, true],
  '%': [2, true],
  '^': [3, false],
  '#': [4, false],
};

/** Each token's mutateStackForInfixTranslation in turn, then the stack emptied onto the output. */
function postfix(tokens: readonly Token[]): Token[] {
  const out: Token[] = [];
  const stack: Token[] = [];
  const top = (): Token => {
    const t = stack[stack.length - 1];
    if (t === undefined) throw emptyStack();
    return t;
  };
  const move = (): void => {
    const t = stack.pop();
    if (t !== undefined) out.push(t);
  };
  for (const token of tokens) {
    switch (token.kind) {
      case 'number':
      case 'variable':
        out.push(token);
        break;
      case 'function':
      case 'custom':
        stack.push(token);
        break;
      case 'operator': {
        const [precedence, left] = PRECEDENCE[token.op];
        for (let t = stack[stack.length - 1]; t !== undefined; t = stack[stack.length - 1]) {
          if (t.kind === 'function') {
            move();
            continue;
          }
          if (t.kind !== 'operator') break;
          const before = PRECEDENCE[t.op][0];
          if (left ? precedence <= before : precedence < before) move();
          else break;
        }
        stack.push(token);
        break;
      }
      case 'bracket':
        if (token.open) {
          stack.push(token);
        } else {
          for (;;) {
            const t = top();
            if (
              t.kind === 'operator' ||
              t.kind === 'function' ||
              t.kind === 'custom' ||
              (t.kind === 'bracket' && !t.open)
            ) {
              move();
            } else {
              break;
            }
          }
          stack.pop();
        }
        break;
      case 'separator':
        while (top().kind !== 'bracket') move();
        break;
    }
  }
  while (stack.length > 0) move();
  return out;
}

/**
 * ExpressionBuilder.build with these variables: the postfix order of the formula, or a FormulaError where Java
 * throws. A variable may not be named as a function.
 */
export function buildFormula(text: string, variables: Iterable<string>): Token[] {
  const names = new Set(variables);
  const tokens = postfix(tokenize(markSigns(text), names));
  for (const name of names) {
    if (RESERVED_NAMES.has(name.toLowerCase())) {
      throw new FormulaError(`Variable '${name}' can not have the same name as a function`);
    }
    for (const fn of Object.keys(CUSTOM_FUNCTIONS)) {
      if (javaEqualsIgnoreCase(fn, name)) {
        throw new FormulaError(`variable '${name}' cannot have the same name as a custom function ${fn}`);
      }
    }
  }
  return tokens;
}

/**
 * ExpressionCache.computes: PostfixExpression.calculate with every variable unknown does not throw. With every value
 * unknown nothing but the stack's shape can throw: an operator or function short of operands (an empty stack), a
 * bracket or separator left in the postfix order (no CalculationToken), or nothing left to return.
 */
export function computes(tokens: readonly Token[] | null): boolean {
  if (tokens === null) return false;
  let depth = 0;
  for (const t of tokens) {
    let pops: number;
    if (t.kind === 'number' || t.kind === 'variable') pops = 0;
    else if (t.kind === 'function') pops = 1;
    else if (t.kind === 'custom') pops = t.argc;
    else if (t.kind === 'operator') pops = t.op === '#' ? 1 : 2;
    else return false;
    if (depth < pops) return false;
    depth = depth - pops + 1;
  }
  return depth > 0;
}
