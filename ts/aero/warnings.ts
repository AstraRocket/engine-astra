// logging/WarningSet as the static analysis fills it: insertion order, and a warning already present (same kind, same
// source parts) is not added again. The engine's translator is a bare DebugTranslator, so a warning's text is its key
// in brackets, then the sources' names (Message.addSourcesToMessageText).
import type { RocketComponent } from '../mass/component';

export type WarningKey =
  | 'DISCONTINUITY'
  | 'OPEN_AIRFRAME_FORWARD'
  | 'AIRFRAME_GAP'
  | 'AIRFRAME_OVERLAP'
  | 'PODSET_FORWARD'
  | 'PODSET_OVERLAP'
  | 'THICK_FIN'
  | 'JAGGED_EDGED_FIN'
  | 'ZERO_AREA_FIN'
  | 'PARALLEL_FINS'
  | 'SUPERSONIC'
  | 'ZERO_VOLUME_BODY'
  | 'TUBE_ISOLATED'
  | 'TUBE_SEPARATION'
  | 'TUBE_OVERLAP';

export interface Warning {
  readonly key: WarningKey;
  /** null for a warning added with no sources, which differs from an empty list only in name. */
  readonly sources: readonly RocketComponent[] | null;
}

const sameSources = (a: Warning['sources'], b: Warning['sources']): boolean =>
  a === null || b === null ? a === b : a.length === b.length && a.every((c, i) => c === b[i]);

const same = (a: Warning, b: Warning): boolean => a.key === b.key && sameSources(a.sources, b.sources);

/** Message.addSourcesToMessageText: the text, then the sources' names in quotes. */
export function withSources(text: string, sources: readonly RocketComponent[] | null): string {
  if (sources === null || sources.length === 0) return text;
  return `${text}:  ${sources.map((c) => `"${c.getName()}"`).join(', ')}`;
}

/** A warning's toString: its key in brackets, then its sources. */
export const warningText = (w: Warning): string => withSources(`[Warning.${w.key}]`, w.sources);

/** The Warning constant's priority: SUPERSONIC's is NORMAL, every other one these keys name LOW. */
export const warningPriority = (w: Warning): 'LOW' | 'NORMAL' => (w.key === 'SUPERSONIC' ? 'NORMAL' : 'LOW');

export class WarningSet {
  private readonly items: Warning[] = [];

  add(key: WarningKey, ...sources: RocketComponent[]): void {
    this.addWarning({ key, sources });
  }

  /** add(E m) with no sources: PARALLEL_FINS and SUPERSONIC are added this way. */
  addUnsourced(key: WarningKey): void {
    this.addWarning({ key, sources: null });
  }

  addAll(other: WarningSet): void {
    for (const w of other.items) this.addWarning(w);
  }

  private addWarning(w: Warning): void {
    if (this.items.some((have) => same(have, w))) return;
    this.items.push(w);
  }

  get size(): number {
    return this.items.length;
  }

  /** The warnings in the order they were added. */
  list(): readonly Warning[] {
    return this.items;
  }

  texts(): string[] {
    return this.items.map(warningText);
  }
}

/** Every distinct warning a flight's stage sets can raise, numbered for the kernel (ModelWarning.id). */
export class FlightWarningList {
  private readonly items: Warning[] = [];

  /** The warning's row, added the first time it is seen. */
  id(w: Warning): number {
    const at = this.items.findIndex((have) => same(have, w));
    return at >= 0 ? at : this.items.push(w) - 1;
  }

  at(id: number): Warning {
    const w = this.items[id];
    if (w === undefined) throw new Error(`no listed warning ${id}`);
    return w;
  }
}
