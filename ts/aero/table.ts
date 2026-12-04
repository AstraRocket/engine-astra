// The aero table's grid (kernel/src/aero/table.rs, `mach_grid` and `grid`): uniform nodes with every branch point of
// the terms inserted, and the Mach band below LOW_MACH four times finer. Its interpolation bound is stated for the
// default steps (`FORCE_BOUND` and `DRAG_BOUND` there); a coarser grid has a larger one.

/** Mach numbers and angles (degrees) where a term changes branch, kept as nodes. */
const MACH_BREAKS = [0.05, 0.5, 0.9, 1.0, 1.1, 1.5, 2.0];
const AOA_BREAKS_DEG = [10.0, 17.5, 20.0, 45.0];
const LOW_MACH = 0.1;

/** The steps the stated bound holds for. */
export const TABLE_MACH_STEP = 0.01;
export const TABLE_AOA_STEP_DEG = 0.25;

function grid(max: number, step: number, breaks: readonly number[]): number[] {
  const n = Math.ceil(max / step);
  const inside = breaks.filter((b) => b > 0 && b < max);
  const nodes: number[] = [];
  for (let i = 0; i <= n; i++) {
    const x = Math.min(i * step, max);
    if (inside.every((b) => Math.abs(x - b) >= step * 1e-6)) nodes.push(x);
  }
  nodes.push(...inside);
  nodes.sort((a, b) => a - b);
  return nodes.filter((x, i) => i === 0 || Math.abs(x - nodes[i - 1]!) >= step * 1e-6);
}

/** The Mach nodes up to `max`. */
export function machGrid(max: number, step = TABLE_MACH_STEP): number[] {
  const fine = step / 4;
  const n = Math.floor(Math.min(LOW_MACH, max) / fine);
  const breaks: number[] = [];
  for (let i = 1; i <= n; i++) breaks.push(i * fine);
  return grid(max, step, [...breaks, ...MACH_BREAKS]);
}

/** The angle nodes up to `maxDeg`, in radians, converted as java.lang.Math.toRadians does. */
export function aoaGrid(maxDeg: number, stepDeg = TABLE_AOA_STEP_DEG): number[] {
  return grid(maxDeg, stepDeg, AOA_BREAKS_DEG).map((d) => d * 0.017453292519943295);
}
