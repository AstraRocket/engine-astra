// Loads the astra kernel and moves JSON and arrays across its memory (kernel/src/api.rs). Nothing here computes: the
// kernel builds the design, answers every read, and writes its answers in the shapes the app reads.
//
// An answer is the JSON's length (u64), the JSON, zeros to 8 bytes, then a flight's series as raw f64 columns. In
// the JSON, `{"$num": "NaN" | "Infinity" | "-Infinity" | "-0"}` is a number JSON cannot write, and
// `{"$f64": [start, length, missing]}` a column: `missing` 1 keeps a non-finite value NaN, 0 makes it null.

interface KernelExports {
  memory: WebAssembly.Memory;
  astra_alloc(size: number): number;
  astra_free(ptr: number, size: number): void;
  astra_answer_size(answer: number): number;
  astra_free_answer(answer: number): void;
  astra_standard_pressure(altitude: number): number;
  astra_design_new(ptr: number, len: number): number;
  astra_design_free(handle: number): number;
  astra_design_count(): number;
  astra_design_call(handle: number, ptr: number, len: number): number;
  astra_call(ptr: number, len: number): number;
}

/** The exports this loader calls; a kernel without them predates it. */
const REQUIRED_EXPORTS = [
  'astra_alloc',
  'astra_free',
  'astra_answer_size',
  'astra_free_answer',
  'astra_standard_pressure',
  'astra_design_new',
  'astra_design_free',
  'astra_design_count',
  'astra_design_call',
  'astra_call',
] as const;

/**
 * One loaded kernel. A call that traps throws KernelTrapped, and so does every call after it: the instance is dead
 * (LoadKernelOptions.onTrap tells its owner), and a fresh one must be loaded. A refusal throws an Error with the
 * kernel's message.
 */
export interface AstraKernel {
  /** Bytes of linear memory the kernel holds; it only grows, so a leak shows up here. */
  memoryBytes(): number;
  /** The standard atmosphere's pressure (Pa) at an altitude (m). */
  standardPressure(altitude: number): number;
  /** Builds a design from the app's tree in a length unit: its handle. */
  designNew(tree: unknown, lengthUnit: string): number;
  /** Frees a design and the tables built on it. */
  designFree(handle: number): void;
  /** How many designs the kernel holds. */
  designCount(): number;
  /** One read or setter on a design, by its AstraDesign name. */
  designCall(handle: number, method: string, args: readonly unknown[]): unknown;
  /** One helper without a design, by name (`helper` in kernel/src/api.rs lists them). */
  call(method: string, args: readonly unknown[]): unknown;
  /** Whether this kernel trapped: a dead kernel answers nothing again. */
  dead(): boolean;
}

/**
 * The kernel trapped (a WebAssembly.RuntimeError: a panic, which the kernel builds as an abort, or memory it could
 * not grow to). Its memory may be half written, so the instance is dead: this call and every later one on it throw
 * this, and nothing is freed into it. The loader's owner drops it and loads a fresh kernel.
 */
export class KernelTrapped extends Error {
  constructor(
    readonly call: string,
    readonly trap: unknown,
  ) {
    super(`astra kernel trapped in ${call} (${trap instanceof Error ? trap.message : String(trap)})`);
    this.name = 'KernelTrapped';
  }
}

/** The kernel could not hand out memory of this many bytes (null: for an answer it computed). */
export class KernelOutOfMemory extends Error {
  constructor(readonly bytes: number | null) {
    super(`astra kernel could not allocate ${bytes === null ? 'its answer' : `${bytes} bytes`}`);
    this.name = 'KernelOutOfMemory';
  }
}

export interface LoadKernelOptions {
  /** Called once, when the kernel first traps; every call after it throws KernelTrapped. */
  onTrap?: (trapped: KernelTrapped) => void;
}

/** wasm32's address space: no buffer the kernel holds can be larger. */
const MAX_BUFFER_BYTES = 2 ** 32 - 1;

/** The module, its bytes, or a fetch of it (streamed when the response allows). */
export type KernelSource = WebAssembly.Module | BufferSource | Response | PromiseLike<Response>;

/**
 * What the kernel imports: the host's monotonic clock in milliseconds (kernel/src/sim/clock.rs), which only a flight's
 * computation time reads. The window and every worker have `performance`.
 */
export const KERNEL_IMPORTS: WebAssembly.Imports = {
  astra: { astra_now_ms: () => performance.now() },
};

async function instantiate(source: KernelSource): Promise<WebAssembly.Instance> {
  if (source instanceof WebAssembly.Module) return WebAssembly.instantiate(source, KERNEL_IMPORTS);
  if (ArrayBuffer.isView(source) || source instanceof ArrayBuffer) {
    return (await WebAssembly.instantiate(source, KERNEL_IMPORTS)).instance;
  }
  const res = await source;
  if (!res.ok) throw new Error(`astra kernel fetch failed (${res.status})`);
  if (typeof WebAssembly.instantiateStreaming === 'function') {
    return (await WebAssembly.instantiateStreaming(res, KERNEL_IMPORTS)).instance;
  }
  return (await WebAssembly.instantiate(await res.arrayBuffer(), KERNEL_IMPORTS)).instance;
}

/**
 * The exports, each call guarded: a trap marks the instance dead (`dead()` returns the KernelTrapped) and throws, and
 * every call after it throws without entering the kernel.
 */
function guardExports(raw: KernelExports, onTrap: (t: KernelTrapped) => void) {
  let trapped: KernelTrapped | null = null;
  const k = { memory: raw.memory } as KernelExports;
  for (const [name, value] of Object.entries(raw) as [string, unknown][]) {
    if (typeof value !== 'function') continue;
    const call = value as (...args: number[]) => number;
    Object.assign(k, {
      [name]: (...args: number[]): number => {
        if (trapped !== null) throw new KernelTrapped(name, trapped.trap);
        try {
          return call(...args);
        } catch (e) {
          if (!(e instanceof WebAssembly.RuntimeError)) throw e;
          trapped = new KernelTrapped(name, e);
          onTrap(trapped);
          throw trapped;
        }
      },
    });
  }
  return { k, dead: () => trapped };
}

/** A number JSON cannot write, as the kernel reads it. */
function encodeNumber(_key: string, value: unknown): unknown {
  if (typeof value !== 'number' || (Number.isFinite(value) && !Object.is(value, -0))) return value;
  if (Number.isNaN(value)) return { $num: 'NaN' };
  if (Object.is(value, -0)) return { $num: '-0' };
  return { $num: value > 0 ? 'Infinity' : '-Infinity' };
}

const SPECIAL: Record<string, number> = { NaN: Number.NaN, Infinity: Infinity, '-Infinity': -Infinity, '-0': -0 };

/** The answer's JSON with each `$num` a number again and each `$f64` its column. */
function revive(value: unknown, columns: Float64Array): unknown {
  if (Array.isArray(value)) {
    for (let i = 0; i < value.length; i++) {
      const v: unknown = value[i];
      if (typeof v === 'object' && v !== null) value[i] = revive(v, columns);
    }
    return value;
  }
  if (typeof value !== 'object' || value === null) return value;
  const o = value as Record<string, unknown>;
  const num = o['$num'];
  if (typeof num === 'string' && num in SPECIAL) return SPECIAL[num];
  const column = o['$f64'];
  if (Array.isArray(column)) {
    const [start, length, missing] = column as [number, number, number];
    const out = new Array<number | null>(length);
    for (let i = 0; i < length; i++) {
      const x = columns[start + i]!;
      out[i] = missing === 1 || Number.isFinite(x) ? x : null;
    }
    return out;
  }
  for (const key of Object.keys(o)) {
    const v = o[key];
    if (typeof v === 'object' && v !== null) o[key] = revive(v, columns);
  }
  return o;
}

const encoder = new TextEncoder();
const decoder = new TextDecoder();

export async function loadKernel(source: KernelSource, options: LoadKernelOptions = {}): Promise<AstraKernel> {
  const raw = (await instantiate(source)).exports as unknown as KernelExports;
  const exported = raw as unknown as Record<string, unknown>;
  for (const name of REQUIRED_EXPORTS) {
    if (typeof exported[name] !== 'function') throw new Error(`astra kernel has no ${name}: it predates this loader`);
  }
  const { k, dead } = guardExports(raw, (t) => options.onTrap?.(t));

  /**
   * Writes a request into kernel memory for one call, then frees it. A trapped kernel is never freed into. A tree goes
   * as JSON.stringify writes it, as the OpenRocket backends send theirs; a call's arguments keep NaN, infinity and -0.
   */
  const withRequest = <T>(request: unknown, use: (ptr: number, len: number) => T, plain = false): T => {
    const bytes = encoder.encode(plain ? JSON.stringify(request) : JSON.stringify(request, encodeNumber));
    const size = bytes.byteLength;
    if (size > MAX_BUFFER_BYTES) throw new KernelOutOfMemory(size);
    const ptr = k.astra_alloc(size);
    if (ptr === 0) throw new KernelOutOfMemory(size);
    try {
      new Uint8Array(k.memory.buffer, ptr, size).set(bytes);
      return use(ptr, size);
    } finally {
      if (dead() === null) k.astra_free(ptr, size);
    }
  };

  /** Reads the answer the kernel allocated, frees it, and returns its value or throws its refusal. */
  const take = (answer: number): unknown => {
    if (answer === 0) throw new KernelOutOfMemory(null);
    let parsed: { ok?: unknown; error?: string };
    let columns: Float64Array;
    try {
      const size = k.astra_answer_size(answer);
      // A fresh view each read: the kernel's memory can grow, which detaches every earlier ArrayBuffer.
      const view = new DataView(k.memory.buffer, answer, size);
      const jsonLength = Number(view.getBigUint64(0, true));
      const at = 8 + Math.ceil(jsonLength / 8) * 8;
      parsed = JSON.parse(decoder.decode(new Uint8Array(k.memory.buffer, answer + 8, jsonLength))) as typeof parsed;
      columns = new Float64Array(k.memory.buffer.slice(answer + at, answer + size));
    } finally {
      if (dead() === null) k.astra_free_answer(answer);
    }
    if (parsed.error !== undefined) throw new Error(parsed.error);
    return revive(parsed.ok, columns);
  };

  return {
    memoryBytes: () => k.memory.buffer.byteLength,
    standardPressure: (altitude) => k.astra_standard_pressure(altitude),
    designNew: (tree, lengthUnit) =>
      take(withRequest({ tree, lengthUnit }, (ptr, len) => k.astra_design_new(ptr, len), true)) as number,
    designFree: (handle) => {
      k.astra_design_free(handle);
    },
    designCount: () => k.astra_design_count(),
    designCall: (handle, method, args) =>
      take(withRequest({ method, args }, (ptr, len) => k.astra_design_call(handle, ptr, len))),
    call: (method, args) => take(withRequest({ method, args }, (ptr, len) => k.astra_call(ptr, len))),
    dead: () => dead() !== null,
  };
}
