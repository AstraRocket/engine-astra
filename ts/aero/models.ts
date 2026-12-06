// The aerodynamic models the app offers, as the kernel's registry of term replacements builds them
// (kernel/src/aero/models.rs). Adding a model: its id in AeroModelId (web/src/engine/types.ts), its row here, and
// any new terms in the kernel registry. Nothing between the app and the kernel changes.
import type { AeroModelId } from '../../../web/src/engine/types';
import type { AeroModel } from './compile';

/** Each model's kernel replacements; none is OpenRocket's own Extended Barrowman. */
export const AERO_MODEL_TERMS: Readonly<Record<AeroModelId, readonly AeroModel[]>> = {
  openrocket: [],
  // mmrocket-sim's model, built on RASAero II's methods, taken as a whole.
  mmrocket: ['rogersKbf', 'supersonicAero', 'stubbyNoseFloor'],
};
