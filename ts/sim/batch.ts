// The front end of a batch (kernel/src/sim/batch.rs): each sample's options written as a flight's (sim/flight.ts),
// the compiled flight models they fly, and the samples buffer that points at both; the kernel's rows shaped as the
// contract's BatchSummary, as batchBySimulating shapes a summary flight's (web/src/engine/batch.ts): a figure the
// flight did not reach is null, and a sample that failed reports the message its single flight throws. The batch's
// expressions fly in every sample's options, each reduced by the kernel (REDUCE_*) as reduceExpressions reduces a
// flight's series.
import type { BatchExpression, BatchMetric, BatchSummary, ExpressionReduction } from '../../../web/src/engine/types';
import { KernelRefused, writeStruct, type BatchResultRowValues } from '../kernel';
import {
  BATCH_DEPLOYMENT_VELOCITY,
  BATCH_FLIGHT_TIME,
  BATCH_GROUND_HIT_VELOCITY,
  BATCH_LAUNCH_ROD_VELOCITY,
  BATCH_MAX_ACCELERATION,
  BATCH_MAX_ALTITUDE,
  BATCH_MAX_MACH,
  BATCH_MAX_VELOCITY,
  BATCH_OPTIMUM_DELAY,
  BATCH_TIME_TO_APOGEE,
  BatchHeader,
  BatchModel,
  BatchSample,
  REDUCE_APOGEE,
  REDUCE_BURNOUT,
  REDUCE_DEPLOYMENT,
  REDUCE_FINAL,
  REDUCE_MAX,
  REDUCE_MIN,
  REDUCE_SEPARATION,
  STATUS_FLIGHT_FAILED,
  STATUS_OK,
} from '../layout.generated';
import { failureMessage } from './flight';
import type { MassBodyValues } from './motors';
import { javaTrim } from '../expressions/formula';

const REDUCTIONS: Record<ExpressionReduction, number> = {
  max: REDUCE_MAX,
  min: REDUCE_MIN,
  final: REDUCE_FINAL,
  apogee: REDUCE_APOGEE,
  atBurnout: REDUCE_BURNOUT,
  atDeployment: REDUCE_DEPLOYMENT,
  atSeparation: REDUCE_SEPARATION,
};

/**
 * The batch's expressions as the kernel reduces them: each flown one's REDUCE_* code in the program's order (the
 * symbols `flown` lists), and for each requested expression its figure's place among them (-1 for one that does not
 * fly: a fault, or a repeated symbol, which only its first use can have).
 */
export function batchReductions(
  expressions: readonly BatchExpression[],
  flown: readonly string[],
): { codes: number[]; places: number[] } {
  const symbols = expressions.map((e) => javaTrim(e.symbol));
  const places = symbols.map((s, i) => (symbols.indexOf(s) === i ? flown.indexOf(s) : -1));
  const codes = flown.map((symbol) => REDUCTIONS[expressions[symbols.indexOf(symbol)]!.reduction]);
  return { codes, places };
}

/** Each metric's bit in BatchHeader.metrics and its column in BatchResultRow. */
const METRICS: Record<BatchMetric, readonly [bit: number, column: keyof BatchResultRowValues]> = {
  maxAltitude: [BATCH_MAX_ALTITUDE, 'maxAltitude'],
  maxVelocity: [BATCH_MAX_VELOCITY, 'maxVelocity'],
  maxAcceleration: [BATCH_MAX_ACCELERATION, 'maxAcceleration'],
  maxMachNumber: [BATCH_MAX_MACH, 'maxMach'],
  timeToApogee: [BATCH_TIME_TO_APOGEE, 'timeToApogee'],
  flightTime: [BATCH_FLIGHT_TIME, 'flightTime'],
  groundHitVelocity: [BATCH_GROUND_HIT_VELOCITY, 'groundHitVelocity'],
  launchRodVelocity: [BATCH_LAUNCH_ROD_VELOCITY, 'launchRodVelocity'],
  deploymentVelocity: [BATCH_DEPLOYMENT_VELOCITY, 'deploymentVelocity'],
  optimumDelay: [BATCH_OPTIMUM_DELAY, 'optimumDelay'],
};

/** One sample the kernel flies: its model's index, its flight's options and its probe flight's, if it asks for one. */
export interface BatchFlight {
  model: number;
  options: Uint8Array;
  probe: Uint8Array | null;
}

/** Kernel buffers keep their f64 fields 8-byte aligned. */
const align8 = (n: number): number => Math.ceil(n / 8) * 8;

/**
 * The models buffer and the samples buffer for these flights over these models, recording these metrics and reducing
 * each expression the flights calculate as `reductions` (REDUCE_*) says.
 */
export function batchBuffers(
  models: readonly Uint8Array[],
  flights: readonly BatchFlight[],
  metrics: readonly BatchMetric[],
  reductions: readonly number[] = [],
): { models: Uint8Array; samples: Uint8Array } {
  const modelAt: number[] = [];
  let modelsSize = 0;
  for (const m of models) {
    modelAt.push(modelsSize);
    modelsSize = align8(modelsSize + m.byteLength);
  }
  const modelBytes = new Uint8Array(modelsSize);
  models.forEach((m, i) => modelBytes.set(m, modelAt[i]));

  const reductionsAt = BatchHeader.size + models.length * BatchModel.size + flights.length * BatchSample.size;
  const head = align8(reductionsAt + reductions.length * 4);
  let size = head;
  const placed = flights.map((f) => {
    const options = size;
    size = align8(size + f.options.byteLength);
    const probe = f.probe === null ? 0 : size;
    if (f.probe !== null) size = align8(size + f.probe.byteLength);
    return { options, probe };
  });
  const samples = new Uint8Array(size);
  const view = new DataView(samples.buffer);
  writeStruct(view, 0, BatchHeader, {
    sampleCount: flights.length,
    modelCount: models.length,
    metrics: metrics.reduce((bits, m) => bits | METRICS[m][0], 0),
    expressionCount: reductions.length,
  });
  reductions.forEach((code, k) => view.setUint32(reductionsAt + k * 4, code, true));
  let at = BatchHeader.size;
  models.forEach((m, i) => {
    writeStruct(view, at, BatchModel, {
      offset: modelAt[i]!,
      length: m.byteLength,
    });
    at += BatchModel.size;
  });
  flights.forEach((f, i) => {
    const { options, probe } = placed[i]!;
    writeStruct(view, at, BatchSample, {
      model: f.model,
      optionsOffset: options,
      optionsLength: f.options.byteLength,
      probeOffset: probe,
      probeLength: f.probe?.byteLength ?? 0,
      reserved: 0,
    });
    at += BatchSample.size;
    samples.set(f.options, options);
    if (f.probe !== null) samples.set(f.probe, probe);
  });
  return { models: modelBytes, samples };
}

/**
 * One sample's answer as batchBySimulating gives it: the asked figures (null where not finite), or the error, and when
 * the batch has expressions, each requested one's figure from `figures` (the kernel's, in the program's order) by its
 * place among them (`places`, -1 for none). `structures` is the sample's model's stage set structures, for the error.
 */
export function batchSummary(
  row: BatchResultRowValues,
  metrics: readonly BatchMetric[],
  figures: readonly number[] = [],
  places: readonly number[] | null = null,
  structures: readonly (MassBodyValues | undefined)[] = [],
): BatchSummary {
  if (row.status === STATUS_FLIGHT_FAILED) {
    return {
      error: failureMessage(row.failure, [row.failureX, row.failureY, row.failureZ, row.failureW], structures),
    };
  }
  if (row.status !== STATUS_OK) return { error: new KernelRefused('the flight', row.status).message };
  const summary: Partial<Record<BatchMetric, number | null>> = {};
  for (const metric of metrics) {
    const v = row[METRICS[metric][1]];
    summary[metric] = Number.isFinite(v) ? v : null;
  }
  if (places === null) return { figures: summary };
  const finite = (v: number | undefined) => (v !== undefined && Number.isFinite(v) ? v : null);
  return { figures: summary, expressions: places.map((k) => (k < 0 ? null : finite(figures[k]))) };
}
