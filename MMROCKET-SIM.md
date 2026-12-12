# mmrocket-sim reviews: astra's translations

What astra translated from each mmrocket-sim review into its own terms. What the OpenRocket backends took or skipped from the same review is recorded with them, in `engine-java/extract/MMROCKET-SIM`; this file holds only astra's side. Each departure from desktop OpenRocket is in [DIVERGENCE.md](./DIVERGENCE.md).

## Published nozzle exits (2026-10-01)

- **Taken by the host:** their published AeroTech and Loki nozzle exits (`packages/app/src/data/nozzles.json`), matched to the host's motor catalog by maker, designation and casing. The data belongs to the host; astra reads a motor's exit from the design it is handed.
- **Translated:** astra flies a motor's published exit only on the MMRocket model, and only when its stage leaves the exit blank (`resolve_nozzle` in `kernel/src/front/design.rs`); a typed exit wins. The exit is per motor, not a stage total, and counts only while its motor thrusts (`nozzle_areas`), so their unlit-motor Batch fix has nothing to land on.
- **Not carried:** their per-row confidence notes and Loki's machined-exit caution; the field marks a less certain row instead.
