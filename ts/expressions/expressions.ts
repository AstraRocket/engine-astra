// Custom expressions as OpenRocket checks and flies them: the facade's api/Expressions (what is wrong with each
// symbol and formula, in list order, each formula reading the expressions before it) over CustomExpression, its
// IndexExpression (`h[2.5]`, a series at a time) and RangeExpression (`h[1:3]`, a series' samples over a time range).
//
// The kernel calculates them during the flight, as CustomExpressionSimulationListener does after each step
// (kernel/src/sim/expressions/): each expression that flies is compiled here into the kernel's program (layout
// ExpressionSet), its formula and each part's formulas in exp4j's postfix order, every variable resolved to the
// flight's type it reads (a built-in type, an earlier expression, or a type no branch ever has) and every part's
// hash to the part it stands for.
import { writeStruct } from '../kernel';
import {
  EXPRESSION_SYMBOLS,
  ExpressionEntry,
  ExpressionOp,
  ExpressionPart,
  ExpressionSet,
  OP_BUILTIN,
  OP_CUSTOM,
  OP_EXPRESSION,
  OP_FUNCTION,
  OP_NUMBER,
  OP_PART,
  OP_UNKNOWN,
  PART_INDEX,
  PART_RANGE,
} from '../layout.generated';
import { buildFormula, computes, functionCode, javaTrim, OPERATOR_CODES, type Token } from './formula';

/** What the app sends of each expression. */
export interface ExpressionSpec {
  symbol: string;
  expression: string;
}

export type SymbolFault = 'empty' | 'characters' | 'function' | 'taken';
export type FormulaFault = 'empty' | 'characters' | 'formula';

export interface ExpressionFault {
  symbol: SymbolFault | null;
  expression: FormulaFault | null;
}

/**
 * The built-in types by symbol: FlightDataType.ALL_TYPES in its order (the order symbols are tried in a `[`), then
 * astra's own clock `tc`, as the kernel lists them.
 */
const BUILT_IN_SYMBOLS: readonly string[] = EXPRESSION_SYMBOLS;

/** api/Expressions.EXP4J_FUNCTIONS. */
const EXP4J_FUNCTIONS = [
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
  'round',
  'random',
  'log',
  'sin',
  'sinh',
  'sqrt',
  'tan',
  'tanh',
  'log10',
];

/** Functions.AVAILABLE_OPERATORS' function names (the keys before their bracket). */
const OPERATOR_FUNCTIONS = [
  'abs',
  'ceil',
  'floor',
  'sqrt',
  'cbrt',
  'exp',
  'log',
  'sin',
  'cos',
  'tan',
  'asin',
  'acos',
  'atan',
  'sinh',
  'cosh',
  'tanh',
  'log10',
  'round',
  'random',
  'expm1',
  'mean',
  'min',
  'max',
  'var',
  'rms',
  'stdev',
  'lclip',
  'uclip',
  'binf',
  'trapz',
  'tnear',
];

/** Java's String.hashCode. */
function javaHash(s: string): number {
  let h = 0;
  for (let i = 0; i < s.length; i++) h = (Math.imul(31, h) + s.charCodeAt(i)) | 0;
  return h;
}

/** CustomExpression.hash: the variable an index or range stands as, `$` and the sum's digits shifted to letters. */
function hashOf(expression: string, symbol: string): string {
  const sum = (javaHash(expression) + javaHash(symbol)) | 0;
  let out = '$';
  for (const c of String(sum)) out += String.fromCharCode((c === '-' ? 48 : c.charCodeAt(0)) + 17);
  return out;
}

/** StringUtils.isEmpty: nothing but what String.trim removes. */
const isEmpty = (s: string): boolean => javaTrim(s) === '';

/** ExpressionBuilder.build, or null where it throws. */
function build(text: string, variables: Iterable<string>): Token[] | null {
  try {
    return buildFormula(text, variables);
  } catch {
    return null;
  }
}

/** An index or range: the variable it stands as in its formula, the series it reads, and whether it computes. */
type Part = IndexPart | RangePart;

/**
 * CustomExpression.setExpression's substitutions: each `x[...]` with no colon an IndexExpression, then each `x[a:b]`
 * a RangeExpression, x any of `symbols` (tried in their order), each match's text replaced everywhere by its hash.
 */
function substitute(text: string, symbols: readonly string[], doc: readonly string[], parts: Part[]): string {
  const alternation = `(${symbols.join('|')})`;
  let out = text;
  for (const [match] of text.matchAll(new RegExp(`${alternation}\\[[^:]*?\\]`, 'g'))) {
    const open = match.indexOf('[');
    const part = new IndexPart(match.slice(open + 1, match.length - 1), match.slice(0, open), doc);
    parts.push(part);
    out = out.split(match).join(part.hash);
  }
  const indexed = out;
  // Java's `.` matches no line terminator.
  const range = new RegExp(`${alternation}\\[[^\\]]*:[^\\n\\r\\u0085\\u2028\\u2029]*?\\]`, 'g');
  for (const [match] of indexed.matchAll(range)) {
    const open = match.indexOf('[');
    const close = match.indexOf(']');
    const colon = match.indexOf(':');
    const part = new RangePart(match.slice(open + 1, colon), match.slice(colon + 1, close), match.slice(0, open), doc);
    parts.push(part);
    out = out.split(match).join(part.hash);
  }
  return out;
}

/** IndexExpression: the series at the time its formula gives. A `[` inside it is never given a value. */
class IndexPart {
  readonly kind = 'index';
  readonly hash: string;
  readonly tokens: Token[] | null;
  /** The parts inside its formula, which IndexExpression.evaluate never evaluates. */
  readonly parts: Part[] = [];

  constructor(
    text: string,
    readonly symbol: string,
    doc: readonly string[],
  ) {
    this.hash = hashOf(text, symbol);
    // Built while its symbol is still empty: every symbol of the document is a variable.
    const substituted = substitute(text, doc, doc, this.parts);
    this.tokens = build(substituted, [...doc, ...this.parts.map((p) => p.hash)]);
  }

  computes(): boolean {
    return computes(this.tokens) && this.parts.every((p) => p.computes());
  }
}

/** RangeExpression: the series' samples from its start to its end, a time step apart. */
class RangePart {
  readonly kind = 'range';
  readonly hash: string;
  readonly start: Token[] | null;
  readonly end: Token[] | null;

  constructor(
    start: string,
    end: string,
    readonly symbol: string,
    doc: readonly string[],
  ) {
    const from = isEmpty(start) ? '0' : start;
    const to = isEmpty(end) ? 't' : end;
    this.hash = hashOf(symbol + from + to, symbol);
    // Its own symbol is no variable of its bounds.
    const symbols = doc.filter((s) => s !== symbol);
    this.start = build(from, symbols);
    this.end = build(to, symbols);
  }

  computes(): boolean {
    return computes(this.start) && computes(this.end);
  }
}

/** One expression of the list, as CustomExpression builds it in the document as it stands. */
class Expression {
  readonly symbol: string;
  private readonly formula: string;
  readonly parts: Part[] = [];
  private readonly text: string;
  tokens: Token[] | null = null;

  constructor(spec: ExpressionSpec, doc: readonly string[]) {
    this.symbol = javaTrim(spec.symbol);
    this.formula = spec.expression;
    // getAllSymbols leaves its own symbol out.
    const symbols = doc.filter((s) => s !== this.symbol);
    this.text = substitute(this.formula, symbols, doc, this.parts);
  }

  /** api/Expressions.symbolFault against the document's types. */
  symbolFault(doc: readonly string[]): SymbolFault | null {
    const symbol = this.symbol;
    if (symbol === '') return 'empty';
    for (let i = 0; i < symbol.length; i++) {
      const c = symbol[i]!;
      if (!/^\p{L}$/u.test(c) && c !== '_') return 'characters';
    }
    const lower = symbol.toLowerCase();
    if (EXP4J_FUNCTIONS.includes(lower) || OPERATOR_FUNCTIONS.includes(lower)) return 'function';
    return doc.includes(symbol) ? 'taken' : null;
  }

  /** api/Expressions.formulaFault: checkExpression, then checkComputes. */
  formulaFault(doc: readonly string[]): FormulaFault | null {
    if (javaTrim(this.formula) === '') return 'empty';
    if (this.formula.includes('{') || this.formula.includes('}')) return 'characters';
    return this.check(doc) && computes(this.tokens) && this.parts.every((p) => p.computes()) ? null : 'formula';
  }

  /** checkExpression: balanced brackets, a colon only inside `[]`, none of `# $ =`, and it builds. */
  private check(doc: readonly string[]): boolean {
    let round = 0;
    let square = 0;
    for (const c of this.formula) {
      if (c === '(') round++;
      else if (c === ')') round--;
      else if (c === '[') square++;
      else if (c === ']') square--;
      else if (c === ':' && square <= 0) return false;
      else if (c === '#' || c === '$' || c === '=') return false;
    }
    if (round !== 0 || square !== 0) return false;
    // Every type of the document is a variable now, its own symbol too when it is taken.
    this.tokens = build(this.text, [...doc, ...this.parts.map((p) => p.hash)]);
    return this.tokens !== null;
  }
}

/** The list as api/Expressions reads it: each expression in the document as the ones before left it. */
function readList(list: readonly ExpressionSpec[]) {
  const doc = [...BUILT_IN_SYMBOLS];
  const faults: ExpressionFault[] = [];
  const flown: Expression[] = [];
  for (const spec of list) {
    const e = new Expression({ symbol: spec.symbol ?? '', expression: spec.expression ?? '' }, doc);
    const symbol = e.symbolFault(doc);
    const expression = e.formulaFault(doc);
    faults.push({ symbol, expression });
    if (symbol !== null) continue;
    doc.push(e.symbol);
    if (expression === null) flown.push(e);
  }
  return { faults, flown };
}

/** api/Expressions.faultsJson's faults: what is wrong with each symbol and formula, in list order. */
export function checkExpressions(list: readonly ExpressionSpec[]): ExpressionFault[] {
  return readList(list).faults;
}

type Op = readonly [code: number, arg: number];
type Run = { offset: number; count: number };

/** The kernel's program for the expressions a flight calculates, written as layout ExpressionSet lays it out. */
class ProgramWriter {
  private readonly entries: { ops: Run; partOffset: number; partCount: number }[] = [];
  private readonly parts: { kind: number; series: Op; ops: Run; end: Run }[] = [];
  private readonly ops: Op[] = [];
  private readonly constants: number[] = [];

  constructor(
    /** The flown expressions' symbols, in order: OP_EXPRESSION's argument indexes them. */
    private readonly flown: readonly string[],
  ) {}

  /**
   * A type of the document as expression `k` reads it: a built-in type, an earlier expression that flies, or a type
   * no branch ever has (an expression of the document that does not fly).
   */
  private type(name: string, k: number): Op {
    const builtIn = BUILT_IN_SYMBOLS.indexOf(name);
    if (builtIn >= 0) return [OP_BUILTIN, builtIn];
    const j = this.flown.indexOf(name);
    return j >= 0 && j < k ? [OP_EXPRESSION, j] : [OP_UNKNOWN, 0];
  }

  /** A formula's postfix tokens as ops, each variable a part (`parts`, by hash) or a type of the document. */
  private emit(tokens: readonly Token[] | null, k: number, parts: ReadonlyMap<string, Op>): Run {
    const offset = this.ops.length;
    for (const t of tokens ?? []) {
      switch (t.kind) {
        case 'number':
          this.ops.push([OP_NUMBER, this.constants.length]);
          this.constants.push(t.value);
          break;
        case 'variable':
          this.ops.push(parts.get(t.name) ?? this.type(t.name, k));
          break;
        case 'function':
          this.ops.push([OP_FUNCTION, functionCode(t.fn)]);
          break;
        case 'custom':
          this.ops.push([OP_CUSTOM, t.code]);
          break;
        case 'operator':
          this.ops.push([OPERATOR_CODES[t.op], 0]);
          break;
        default:
          // A formula with a bracket left in its postfix order does not compute, and never flies.
          throw new Error('astra: a custom expression that does not compute was compiled');
      }
    }
    return { offset, count: this.ops.length - offset };
  }

  /** Expression `k`: its parts in order, then its formula, each hash read as the last part that stands as it. */
  add(e: Expression, k: number): void {
    const partOffset = this.parts.length;
    const none = new Map<string, Op>();
    for (const p of e.parts) {
      const series = this.type(p.symbol, k);
      if (p.kind === 'index') {
        // A part inside an index is never given a value.
        const nested = new Map<string, Op>(p.parts.map((q) => [q.hash, [OP_UNKNOWN, 0]]));
        const ops = this.emit(p.tokens, k, nested);
        this.parts.push({ kind: PART_INDEX, series, ops, end: { offset: 0, count: 0 } });
      } else {
        const ops = this.emit(p.start, k, none);
        const end = this.emit(p.end, k, none);
        this.parts.push({ kind: PART_RANGE, series, ops, end });
      }
    }
    const byHash = new Map<string, Op>(e.parts.map((p, i) => [p.hash, [OP_PART, i]]));
    const ops = this.emit(e.tokens, k, byHash);
    this.entries.push({ ops, partOffset, partCount: e.parts.length });
  }

  bytes(): Uint8Array {
    const size =
      ExpressionSet.size +
      this.entries.length * ExpressionEntry.size +
      this.parts.length * ExpressionPart.size +
      this.ops.length * ExpressionOp.size +
      this.constants.length * 8;
    const out = new Uint8Array(size);
    const view = new DataView(out.buffer);
    writeStruct(view, 0, ExpressionSet, {
      expressionCount: this.entries.length,
      partCount: this.parts.length,
      opCount: this.ops.length,
      constantCount: this.constants.length,
    });
    let at = ExpressionSet.size;
    for (const e of this.entries) {
      writeStruct(view, at, ExpressionEntry, {
        opOffset: e.ops.offset,
        opCount: e.ops.count,
        partOffset: e.partOffset,
        partCount: e.partCount,
      });
      at += ExpressionEntry.size;
    }
    for (const p of this.parts) {
      writeStruct(view, at, ExpressionPart, {
        kind: p.kind,
        seriesKind: p.series[0],
        series: p.series[1],
        opOffset: p.ops.offset,
        opCount: p.ops.count,
        endOffset: p.end.offset,
        endCount: p.end.count,
        reserved: 0,
      });
      at += ExpressionPart.size;
    }
    for (const [code, arg] of this.ops) {
      writeStruct(view, at, ExpressionOp, { code, arg });
      at += ExpressionOp.size;
    }
    for (const c of this.constants) {
      view.setFloat64(at, c, true);
      at += 8;
    }
    return out;
  }
}

/** The expressions a flight calculates: the kernel's program, and the symbols of those that fly, in its order. */
export interface CompiledExpressions {
  /** The ExpressionSet buffer; null when none of the list flies. */
  program: Uint8Array | null;
  symbols: string[];
}

/** Lists compiled lately, by their symbols and formulas, the latest last: flight after flight compiles the same list. */
const compiledLists = new Map<string, CompiledExpressions>();
const COMPILED_LISTS_KEPT = 8;

/**
 * The list read as api/Expressions reads it, the expressions with no fault compiled for the kernel, in list order. A
 * list compiled lately is not compiled again: the program depends only on each symbol and formula. The program buffer
 * is shared, so it is only ever copied from; the symbols are the caller's own.
 */
export function compileExpressions(list: readonly ExpressionSpec[]): CompiledExpressions {
  const key = JSON.stringify(list.map((spec) => [spec.symbol ?? '', spec.expression ?? '']));
  let compiled = compiledLists.get(key);
  if (compiled === undefined) compiled = compileList(list);
  else compiledLists.delete(key);
  compiledLists.set(key, compiled);
  const oldest = compiledLists.keys().next();
  if (compiledLists.size > COMPILED_LISTS_KEPT && oldest.done !== true) compiledLists.delete(oldest.value);
  return { program: compiled.program, symbols: [...compiled.symbols] };
}

function compileList(list: readonly ExpressionSpec[]): CompiledExpressions {
  const { flown } = readList(list);
  const symbols = flown.map((e) => e.symbol);
  if (flown.length === 0) return { program: null, symbols };
  const writer = new ProgramWriter(symbols);
  flown.forEach((e, k) => writer.add(e, k));
  return { program: writer.bytes(), symbols };
}
