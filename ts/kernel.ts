// Loads the astra kernel and moves buffers in and out of its memory. Every offset comes from layout.generated.ts,
// which the kernel's own tests write from what rustc laid out, so this file never computes one.
import {
  AeroResult,
  BatchResultRow,
  CheckResult,
  FlightBranchRow,
  FlightEventRow,
  FlightHeader,
  FlightRow,
  FlightWarningRow,
  MotorEvalResult,
  MotorEvalRow,
  MotorTimelineRow,
  PlacementEvalRow,
  ReplayPoint,
  STATUS_FLIGHT_FAILED,
  STATUS_OK,
  SweepPartResult,
  SweepPoint,
  SweepPointResult,
  SweepRequest,
  SweepResult,
  TableGrid,
  TableRow,
  LAYOUT_VERSION,
  MODEL_MAGIC,
  ModelHeader,
  type ScalarTag,
  type StructLayout,
} from './layout.generated';

interface KernelExports {
  memory: WebAssembly.Memory;
  astra_layout_version(): number;
  astra_alloc(size: number): number;
  astra_free(ptr: number, size: number): void;
  astra_check_model(model: number, len: number, out: number): number;
  astra_aero_forces(model: number, len: number, mach: number, aoa: number, theta: number, out: number): number;
  astra_aero_sweep(model: number, len: number, req: number, reqLen: number, out: number, outLen: number): number;
  astra_worst_theta(model: number, len: number, mach: number, aoa: number): number;
  astra_standard_pressure(altitude: number): number;
  astra_aero_table(model: number, len: number, grid: number, gridLen: number, out: number, outLen: number): number;
  astra_aero_table_lookup(
    grid: number,
    gridLen: number,
    rows: number,
    rowsLen: number,
    mach: number,
    aoa: number,
    out: number,
    outLen: number,
  ): number;
  astra_aero_point(model: number, len: number, mach: number, aoa: number, out: number, outLen: number): number;
  astra_motor_timeline(model: number, len: number, out: number, outLen: number): number;
  astra_motor_eval(model: number, len: number, time: number, pressure: number, out: number, outLen: number): number;
  astra_flight(model: number, len: number, options: number, optionsLen: number): number;
  astra_batch(
    models: number,
    modelsLen: number,
    samples: number,
    samplesLen: number,
    out: number,
    outLen: number,
  ): number;
  astra_expression_replay(options: number, optionsLen: number, rows: number, rowsLen: number, count: number): number;
}

type Values<F extends string> = Record<F, number>;
type FieldsOf<L> = L extends StructLayout<infer F> ? F : never;

export type ModelHeaderValues = Omit<Values<FieldsOf<typeof ModelHeader>>, 'magic' | 'layoutVersion'>;
export type CheckResultValues = Values<FieldsOf<typeof CheckResult>>;
export type AeroResultValues = Values<FieldsOf<typeof AeroResult>>;
export type SweepPointResultValues = Values<FieldsOf<typeof SweepPointResult>>;
export type SweepPartResultValues = Values<FieldsOf<typeof SweepPartResult>>;
export type TableRowValues = Values<FieldsOf<typeof TableRow>>;
export type MotorTimelineRowValues = Values<FieldsOf<typeof MotorTimelineRow>>;
export type MotorEvalResultValues = Values<FieldsOf<typeof MotorEvalResult>>;
export type MotorEvalRowValues = Values<FieldsOf<typeof MotorEvalRow>>;
export type PlacementEvalRowValues = Values<FieldsOf<typeof PlacementEvalRow>>;
export type FlightHeaderValues = Values<FieldsOf<typeof FlightHeader>>;
export type FlightBranchRowValues = Values<FieldsOf<typeof FlightBranchRow>>;
export type FlightRowValues = Values<FieldsOf<typeof FlightRow>>;
export type FlightEventRowValues = Values<FieldsOf<typeof FlightEventRow>>;
export type FlightWarningRowValues = Values<FieldsOf<typeof FlightWarningRow>>;
export type BatchResultRowValues = Values<FieldsOf<typeof BatchResultRow>>;

/** A batch's answer (kernel/src/sim/batch.rs): one row per sample, in order, and each sample's expression figures. */
export interface BatchOutput {
  rows: BatchResultRowValues[];
  /** Per sample, one figure per expression the samples calculate, in the program's order. */
  figures: number[][];
  /** The answer's bytes as the kernel wrote them, for an exact comparison between builds. */
  bytes: Uint8Array;
}

/** One branch of a flight: how it ended, every point, every event, and its custom expressions' values. */
export interface FlightBranchOutput {
  branch: FlightBranchRowValues;
  rows: FlightRowValues[];
  events: FlightEventRowValues[];
  /** Per expression the flight calculates, in the program's order, its value at each point (NaN where it has none). */
  expressions: Float64Array[];
}

/** A branch replayed through the expressions (astra_expression_replay): whether the listener ran, and the values. */
export interface ReplayOutput {
  ran: boolean;
  /** Per expression, its value at each point. */
  expressions: Float64Array[];
}

/** One point fed to a replay: the row, the STORED_* parts it stored, and the listener's run there, if any. */
export interface ReplayRow {
  row: FlightRowValues;
  stored: number;
  posted: boolean;
  timeStep: number;
}

/** A flight's answer (kernel/src/sim/flight/): the first branch's summary, every branch, the flight's warnings. */
export interface FlightOutput {
  header: FlightHeaderValues;
  branches: FlightBranchOutput[];
  warnings: FlightWarningRowValues[];
  /** The answer's bytes as the kernel wrote them, for an exact comparison between builds. */
  bytes: Uint8Array;
}

/** The motors and the rocket at one time (kernel/src/sim/motor.rs): the totals, each motor, each placement. */
export interface MotorEvalOutput {
  result: MotorEvalResultValues;
  motors: MotorEvalRowValues[];
  placements: PlacementEvalRowValues[];
}

/** A tabulated design (kernel/src/aero/table.rs): its grid buffer and its rows, ready for lookups. */
export interface AeroTableBuffers {
  grid: Uint8Array;
  rows: Uint8Array;
}

/** One sweep point: a Mach number, and the altitude whose standard-atmosphere conditions apply, if any. */
export interface SweepPointInput {
  mach: number;
  altitude: number | null;
}

/** A sweep's rows: one per point, and one per point and part (point-major). */
export interface SweepOutput {
  points: SweepPointResultValues[];
  parts: SweepPartResultValues[][];
}

/** The kernel refused a buffer; the status names why (layout.generated.ts, STATUS_*). */
export class KernelRefused extends Error {
  constructor(
    readonly call: string,
    readonly status: number,
  ) {
    super(`astra kernel refused ${call} (status ${status})`);
    this.name = 'KernelRefused';
  }
}

/** A flight the kernel stopped (STATUS_FLIGHT_FAILED): which check (FAIL_*), and the value or vector it printed. */
export class FlightFailed extends Error {
  constructor(
    readonly failure: number,
    readonly value: readonly [number, number, number],
  ) {
    super(`astra kernel stopped the flight (failure ${failure})`);
    this.name = 'FlightFailed';
  }
}

export interface AstraKernel {
  layoutVersion(): number;
  /** Bytes of linear memory the kernel holds; it only grows, so a leak shows up here. */
  memoryBytes(): number;
  /** Writes a model header into kernel memory and returns what the kernel read back. */
  checkModel(header: ModelHeaderValues): CheckResultValues;
  /** The whole rocket's CP, CNa and CN for a compiled model buffer at a Mach number, angle of attack and roll angle. */
  aeroForces(model: Uint8Array, mach: number, aoaRad: number, thetaRad: number): AeroResultValues;
  /** The aero sweep of a compiled model over its points, at one angle of attack, roll angle and roll rate. */
  aeroSweep(
    model: Uint8Array,
    partCount: number,
    points: readonly SweepPointInput[],
    aoaRad: number,
    thetaRad: number,
    rollRate: number,
  ): SweepOutput;
  /** getWorstCP's roll angle (rad) at a Mach number and angle of attack. */
  worstTheta(model: Uint8Array, mach: number, aoaRad: number): number;
  /** The standard atmosphere's pressure (Pa) at an altitude (m). */
  standardPressure(altitude: number): number;
  /** Tabulates a model over Mach numbers and angles (rad), both ascending. */
  aeroTable(model: Uint8Array, machs: readonly number[], aoasRad: readonly number[]): AeroTableBuffers;
  /** Interpolates a table at a Mach number and angle (rad). */
  tableLookup(table: AeroTableBuffers, mach: number, aoaRad: number): TableRowValues;
  /** Direct evaluation at a Mach number and angle (rad): what a table node holds. */
  aeroPoint(model: Uint8Array, mach: number, aoaRad: number): TableRowValues;
  /** Each motor's ignition, burnout and ejection (s) on a model's motor timeline. */
  motorTimeline(model: Uint8Array, motorCount: number): MotorTimelineRowValues[];
  /** The motors and the rocket at a time (s) on the motor timeline, the thrust corrected for an air pressure (Pa). */
  motorEval(
    model: Uint8Array,
    motorCount: number,
    placementCount: number,
    time: number,
    pressure: number,
  ): MotorEvalOutput;
  /**
   * Flies a flight buffer (the stage sets' models, the launch configuration's first) under an options buffer
   * (FlightOptions and its levels). A refused model or options throws KernelRefused; a flight the kernel stopped
   * throws FlightFailed.
   */
  flight(model: Uint8Array, options: Uint8Array): FlightOutput;
  /**
   * Flies a batch: the models buffer (flight model buffers) and the samples buffer (BatchHeader, its rows, the
   * expressions' reductions and each sample's options) for `count` samples reducing `expressions` expressions. A
   * refused buffer throws KernelRefused; a sample that failed reports its status in its row.
   */
  batch(models: Uint8Array, samples: Uint8Array, count: number, expressions?: number): BatchOutput;
  /**
   * Replays a recorded branch through the expressions an options buffer carries, as the flight's listener would have
   * calculated them there: for comparing the kernel's evaluator with OpenRocket's on OpenRocket's own data. Null for a
   * refused buffer.
   */
  replayExpressions(options: Uint8Array, rows: readonly ReplayRow[]): ReplayOutput | null;
}

export class KernelLayoutMismatch extends Error {
  constructor(readonly kernel: number) {
    super(`astra kernel layout ${kernel} does not match the front end's ${LAYOUT_VERSION}`);
    this.name = 'KernelLayoutMismatch';
  }
}

// WASM is little-endian.
function put(view: DataView, at: number, type: ScalarTag, value: number): void {
  if (type === 'u32') view.setUint32(at, value, true);
  else view.setFloat64(at, value, true);
}

function get(view: DataView, at: number, type: ScalarTag): number {
  return type === 'u32' ? view.getUint32(at, true) : view.getFloat64(at, true);
}

/** Writes one struct at `at` in `view`, every field at the offset rustc gave it. */
export function writeStruct<F extends string>(view: DataView, at: number, layout: StructLayout<F>, values: Values<F>) {
  for (const [name, field] of Object.entries(layout.fields) as [F, StructLayout<F>['fields'][F]][]) {
    put(view, at + field.offset, field.type, values[name]);
  }
}

function write<F extends string>(memory: WebAssembly.Memory, ptr: number, layout: StructLayout<F>, values: Values<F>) {
  writeStruct(new DataView(memory.buffer, ptr, layout.size), 0, layout, values);
}

/** Reads one struct at `at` in `view`. */
function readStruct<F extends string>(view: DataView, at: number, layout: StructLayout<F>): Values<F> {
  const out = {} as Values<F>;
  for (const [name, field] of Object.entries(layout.fields) as [F, StructLayout<F>['fields'][F]][]) {
    out[name] = get(view, at + field.offset, field.type);
  }
  return out;
}

function read<F extends string>(memory: WebAssembly.Memory, ptr: number, layout: StructLayout<F>, at = 0): Values<F> {
  // A fresh view: the kernel's memory can grow, which detaches every earlier ArrayBuffer.
  return readStruct(new DataView(memory.buffer, ptr + at, layout.size), 0, layout);
}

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

// eslint-disable-next-line max-lines-per-function -- one binding per kernel export, each copying its buffers in and out
export async function loadKernel(source: KernelSource): Promise<AstraKernel> {
  const k = (await instantiate(source)).exports as unknown as KernelExports;
  const version = k.astra_layout_version();
  if (version !== LAYOUT_VERSION) throw new KernelLayoutMismatch(version);

  // Every call allocates its own buffers and frees them before returning, so nothing leaks across calls.
  const withBuffer = <T>(size: number, use: (ptr: number) => T): T => {
    const ptr = k.astra_alloc(size);
    try {
      return use(ptr);
    } finally {
      k.astra_free(ptr, size);
    }
  };

  return {
    layoutVersion: () => version,
    memoryBytes: () => k.memory.buffer.byteLength,
    checkModel: (header) =>
      withBuffer(ModelHeader.size, (model) =>
        withBuffer(CheckResult.size, (out) => {
          write(k.memory, model, ModelHeader, {
            ...header,
            magic: MODEL_MAGIC,
            layoutVersion: LAYOUT_VERSION,
          });
          k.astra_check_model(model, ModelHeader.size, out);
          return read(k.memory, out, CheckResult);
        }),
      ),
    aeroForces: (model, mach, aoaRad, thetaRad) =>
      withBuffer(model.byteLength, (ptr) =>
        withBuffer(AeroResult.size, (out) => {
          new Uint8Array(k.memory.buffer, ptr, model.byteLength).set(model);
          k.astra_aero_forces(ptr, model.byteLength, mach, aoaRad, thetaRad, out);
          return read(k.memory, out, AeroResult);
        }),
      ),
    aeroSweep: (model, partCount, points, aoaRad, thetaRad, rollRate) => {
      const request = new Uint8Array(SweepRequest.size + points.length * SweepPoint.size);
      const view = new DataView(request.buffer);
      writeStruct(view, 0, SweepRequest, {
        pointCount: points.length,
        reserved: 0,
        aoa: aoaRad,
        theta: thetaRad,
        rollRate,
      });
      points.forEach((p, i) =>
        writeStruct(view, SweepRequest.size + i * SweepPoint.size, SweepPoint, {
          mach: p.mach,
          altitude: p.altitude ?? 0,
          hasAltitude: p.altitude === null ? 0 : 1,
          reserved: 0,
        }),
      );
      const outSize =
        SweepResult.size + points.length * SweepPointResult.size + points.length * partCount * SweepPartResult.size;
      return withBuffer(model.byteLength, (mp) =>
        withBuffer(request.byteLength, (rp) =>
          withBuffer(outSize, (op) => {
            new Uint8Array(k.memory.buffer, mp, model.byteLength).set(model);
            new Uint8Array(k.memory.buffer, rp, request.byteLength).set(request);
            const status = k.astra_aero_sweep(mp, model.byteLength, rp, request.byteLength, op, outSize);
            if (status !== STATUS_OK) throw new KernelRefused('the sweep', status);
            let at = SweepResult.size;
            const rows: SweepPointResultValues[] = [];
            for (let i = 0; i < points.length; i++, at += SweepPointResult.size) {
              rows.push(read(k.memory, op, SweepPointResult, at));
            }
            const parts: SweepPartResultValues[][] = [];
            for (let i = 0; i < points.length; i++) {
              const row: SweepPartResultValues[] = [];
              for (let j = 0; j < partCount; j++, at += SweepPartResult.size) {
                row.push(read(k.memory, op, SweepPartResult, at));
              }
              parts.push(row);
            }
            return { points: rows, parts };
          }),
        ),
      );
    },
    aeroTable: (model, machs, aoasRad) => {
      const grid = new Uint8Array(TableGrid.size + (machs.length + aoasRad.length) * 8);
      const view = new DataView(grid.buffer);
      writeStruct(view, 0, TableGrid, {
        machCount: machs.length,
        aoaCount: aoasRad.length,
      });
      [...machs, ...aoasRad].forEach((v, i) => view.setFloat64(TableGrid.size + i * 8, v, true));
      const rowsSize = machs.length * aoasRad.length * TableRow.size;
      return withBuffer(model.byteLength, (mp) =>
        withBuffer(grid.byteLength, (gp) =>
          withBuffer(rowsSize, (op) => {
            new Uint8Array(k.memory.buffer, mp, model.byteLength).set(model);
            new Uint8Array(k.memory.buffer, gp, grid.byteLength).set(grid);
            const status = k.astra_aero_table(mp, model.byteLength, gp, grid.byteLength, op, rowsSize);
            if (status !== STATUS_OK) throw new KernelRefused('the table', status);
            return {
              grid,
              rows: new Uint8Array(k.memory.buffer, op, rowsSize).slice(),
            };
          }),
        ),
      );
    },
    tableLookup: (table, mach, aoaRad) =>
      withBuffer(table.grid.byteLength, (gp) =>
        withBuffer(table.rows.byteLength, (rp) =>
          withBuffer(TableRow.size, (op) => {
            new Uint8Array(k.memory.buffer, gp, table.grid.byteLength).set(table.grid);
            new Uint8Array(k.memory.buffer, rp, table.rows.byteLength).set(table.rows);
            const status = k.astra_aero_table_lookup(
              gp,
              table.grid.byteLength,
              rp,
              table.rows.byteLength,
              mach,
              aoaRad,
              op,
              TableRow.size,
            );
            if (status !== STATUS_OK) throw new KernelRefused('the table lookup', status);
            return read(k.memory, op, TableRow);
          }),
        ),
      ),
    aeroPoint: (model, mach, aoaRad) =>
      withBuffer(model.byteLength, (mp) =>
        withBuffer(TableRow.size, (op) => {
          new Uint8Array(k.memory.buffer, mp, model.byteLength).set(model);
          const status = k.astra_aero_point(mp, model.byteLength, mach, aoaRad, op, TableRow.size);
          if (status !== STATUS_OK) throw new KernelRefused('the point', status);
          return read(k.memory, op, TableRow);
        }),
      ),
    motorTimeline: (model, motorCount) => {
      const outSize = Math.max(1, motorCount) * MotorTimelineRow.size;
      return withBuffer(model.byteLength, (mp) =>
        withBuffer(outSize, (op) => {
          new Uint8Array(k.memory.buffer, mp, model.byteLength).set(model);
          const status = k.astra_motor_timeline(mp, model.byteLength, op, outSize);
          if (status !== STATUS_OK) throw new KernelRefused('the motor timeline', status);
          const rows: MotorTimelineRowValues[] = [];
          for (let i = 0; i < motorCount; i++)
            rows.push(read(k.memory, op, MotorTimelineRow, i * MotorTimelineRow.size));
          return rows;
        }),
      );
    },
    motorEval: (model, motorCount, placementCount, time, pressure) => {
      const outSize = MotorEvalResult.size + motorCount * MotorEvalRow.size + placementCount * PlacementEvalRow.size;
      return withBuffer(model.byteLength, (mp) =>
        withBuffer(outSize, (op) => {
          new Uint8Array(k.memory.buffer, mp, model.byteLength).set(model);
          const status = k.astra_motor_eval(mp, model.byteLength, time, pressure, op, outSize);
          if (status !== STATUS_OK) throw new KernelRefused('the motor evaluation', status);
          let at = MotorEvalResult.size;
          const motors: MotorEvalRowValues[] = [];
          for (let i = 0; i < motorCount; i++, at += MotorEvalRow.size)
            motors.push(read(k.memory, op, MotorEvalRow, at));
          const placements: PlacementEvalRowValues[] = [];
          for (let i = 0; i < placementCount; i++, at += PlacementEvalRow.size) {
            placements.push(read(k.memory, op, PlacementEvalRow, at));
          }
          return {
            result: read(k.memory, op, MotorEvalResult),
            motors,
            placements,
          };
        }),
      );
    },
    flight: (model, options) =>
      withBuffer(model.byteLength, (mp) =>
        withBuffer(options.byteLength, (op) => {
          new Uint8Array(k.memory.buffer, mp, model.byteLength).set(model);
          new Uint8Array(k.memory.buffer, op, options.byteLength).set(options);
          const out = k.astra_flight(mp, model.byteLength, op, options.byteLength);
          const header = read(k.memory, out, FlightHeader);
          const size =
            header.status === STATUS_OK
              ? FlightHeader.size +
                header.branchCount * FlightBranchRow.size +
                header.rowCount * FlightRow.size +
                header.eventCount * FlightEventRow.size +
                header.warningCount * FlightWarningRow.size +
                header.rowCount * header.expressionCount * 8
              : FlightHeader.size;
          try {
            if (header.status === STATUS_FLIGHT_FAILED) {
              throw new FlightFailed(header.failure, [header.failureX, header.failureY, header.failureZ]);
            }
            if (header.status !== STATUS_OK) throw new KernelRefused('the flight', header.status);
            const bytes = new Uint8Array(k.memory.buffer, out, size).slice();
            const view = new DataView(bytes.buffer);
            let at = FlightHeader.size;
            const rowsOf = <F extends string>(n: number, layout: StructLayout<F>): Values<F>[] => {
              const list: Values<F>[] = [];
              for (let i = 0; i < n; i++, at += layout.size) list.push(readStruct(view, at, layout));
              return list;
            };
            const branchRows = rowsOf(header.branchCount, FlightBranchRow);
            const rows = branchRows.map((b) => rowsOf(b.rowCount, FlightRow));
            const events = branchRows.map((b) => rowsOf(b.eventCount, FlightEventRow));
            const warnings = rowsOf(header.warningCount, FlightWarningRow);
            const n = header.expressionCount;
            const branches = branchRows.map((branch, i) => {
              const expressions = Array.from({ length: n }, () => new Float64Array(branch.rowCount));
              for (let r = 0; r < branch.rowCount; r++) {
                for (let k = 0; k < n; k++, at += 8) expressions[k]![r] = view.getFloat64(at, true);
              }
              return { branch, rows: rows[i]!, events: events[i]!, expressions };
            });
            return { header, branches, warnings, bytes };
          } finally {
            k.astra_free(out, size);
          }
        }),
      ),
    batch: (models, samples, count, expressions = 0) => {
      const size = count * BatchResultRow.size + count * expressions * 8;
      const outSize = Math.max(1, size);
      return withBuffer(models.byteLength, (mp) =>
        withBuffer(samples.byteLength, (sp) =>
          withBuffer(outSize, (op) => {
            new Uint8Array(k.memory.buffer, mp, models.byteLength).set(models);
            new Uint8Array(k.memory.buffer, sp, samples.byteLength).set(samples);
            const status = k.astra_batch(mp, models.byteLength, sp, samples.byteLength, op, outSize);
            if (status !== STATUS_OK) throw new KernelRefused('the batch', status);
            const bytes = new Uint8Array(k.memory.buffer, op, size).slice();
            const view = new DataView(bytes.buffer);
            const rows: BatchResultRowValues[] = [];
            for (let i = 0; i < count; i++) rows.push(readStruct(view, i * BatchResultRow.size, BatchResultRow));
            const at = count * BatchResultRow.size;
            const figures = rows.map((_, i) =>
              Array.from({ length: expressions }, (_v, e) => view.getFloat64(at + (i * expressions + e) * 8, true)),
            );
            return { rows, figures, bytes };
          }),
        ),
      );
    },
    replayExpressions: (options, points) => {
      const count = points.length;
      const input = new Uint8Array(Math.max(1, count * (FlightRow.size + ReplayPoint.size)));
      const view = new DataView(input.buffer);
      points.forEach((p, i) => {
        writeStruct(view, i * FlightRow.size, FlightRow, p.row);
        writeStruct(view, count * FlightRow.size + i * ReplayPoint.size, ReplayPoint, {
          stored: p.stored,
          posted: p.posted ? 1 : 0,
          timeStep: p.timeStep,
        });
      });
      return withBuffer(options.byteLength, (opts) =>
        withBuffer(input.byteLength, (rp) => {
          new Uint8Array(k.memory.buffer, opts, options.byteLength).set(options);
          new Uint8Array(k.memory.buffer, rp, input.byteLength).set(input);
          const out = k.astra_expression_replay(opts, options.byteLength, rp, input.byteLength, count);
          if (out === 0) return null;
          // The front: whether the listener ran, and the expressions' count.
          const n = new DataView(k.memory.buffer, out, 8).getUint32(4, true);
          const size = 8 + count * n * 8;
          try {
            const answer = new DataView(k.memory.buffer.slice(out, out + size));
            const expressions = Array.from({ length: n }, (_v, e) =>
              Float64Array.from({ length: count }, (_w, r) => answer.getFloat64(8 + (r * n + e) * 8, true)),
            );
            return { ran: answer.getUint32(0, true) === 1, expressions };
          } finally {
            k.astra_free(out, size);
          }
        }),
      );
    },
    standardPressure: (altitude) => k.astra_standard_pressure(altitude),
    worstTheta: (model, mach, aoaRad) =>
      withBuffer(model.byteLength, (ptr) => {
        new Uint8Array(k.memory.buffer, ptr, model.byteLength).set(model);
        return k.astra_worst_theta(ptr, model.byteLength, mach, aoaRad);
      }),
  };
}
