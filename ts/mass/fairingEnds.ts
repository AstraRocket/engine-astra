import type { ComponentNode } from '../../../web/src/engine/types';

type FairingEnd = 'streamlined' | 'halfround' | 'box';

const asEnd = (v: unknown): FairingEnd | null => (v === 'streamlined' || v === 'halfround' || v === 'box' ? v : null);

/**
 * A shroud's two ends, as mmrocket-sim's shroudEnds reads them: each its own key, else the older single
 * `fairingShape` both ends share, else half-round. The app's panel, drawing and writer read the same function
 * (web/src/tree/fairingEnds.ts), so what they show is what astra flies.
 */
export function fairingEnds(n: ComponentNode): { fore: FairingEnd; aft: FairingEnd } {
  const legacy = asEnd(n['fairingShape']) ?? 'halfround';
  return { fore: asEnd(n['fairingForeShape']) ?? legacy, aft: asEnd(n['fairingAftShape']) ?? legacy };
}
