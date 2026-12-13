# mmrocket-sim reviews: astra's translations

What astra translated from each mmrocket-sim review into its own terms. What the OpenRocket backends took or skipped from the same review is recorded with them, in `engine-java/extract/MMROCKET-SIM`; this file holds only astra's side. Each departure from desktop OpenRocket is in [DIVERGENCE.md](./DIVERGENCE.md).

## Published nozzle exits (2026-10-01)

- **Taken by the host:** their published AeroTech and Loki nozzle exits (`packages/app/src/data/nozzles.json`), matched to the host's motor catalog by maker, designation and casing. The data belongs to the host; astra reads a motor's exit from the design it is handed.
- **Translated:** astra flies a motor's published exit only on the MMRocket model, and only when its stage leaves the exit blank (`resolve_nozzle` in `kernel/src/front/design.rs`); a typed exit wins. The exit is per motor, not a stage total, and counts only while its motor thrusts (`nozzle_areas`), so their unlit-motor Batch fix has nothing to land on.
- **Not carried:** their per-row confidence notes and Loki's machined-exit caution; the field marks a less certain row instead.

## Supersonic base floor and two-edge fin sweep relief (2026-12-12)

- **Translated:** the R-100 base floor is its own term, `Term::BaseDragFloor`, which both `rogersKbf` and `supersonicAero` replace (`drag::effective_base_cd`). The 1.2/M² cap stays `Term::BaseDragCap`, the supersonic model's alone, so Kbf alone gets the floor without the cap, as in engine-java.
- **Translated:** the two-edge sweep law (`thickness_wave_sweep_factor` in `kernel/src/aero/fin.rs`) sits inside the terms that already held the old sweep relief, `FinSectionPressure` and `FinThicknessWave`, so no model's term list moved. The trailing edge's sweep cosine is a new `FinAero` field, `cos_gamma_trail`, sampled in `front/aero/geometry.rs` as `cos_gamma_lead` is (layout version 18).
- **Not carried:** their research switches to fly the old laws; neither engine keeps them.
- **Held to engine-java:** the Java goldens were rewritten from engine-java with the same change, and the kernel matches them. No recorded flight or batch answer moved.
- **Nozzles:** their measured exits for three Loki motors reach astra through the host's re-synced table; nothing in astra changed for them.

## Afterbody walk in station order and the supersonic fin CNa bridge (2026-12-12)

- **Translated:** the afterbody factor (`afterbody_factor` in `kernel/src/front/aero/geometry.rs`) walks the parent's symmetric siblings in station order from the parent's aft end, as engine-java's `calculateAfterbodyFactor` does: contiguous parts add their length, overlapping ones their length past the body so far, and the first gap ends the walk, within 1e-6 m. A fin root overhanging the parent's aft end subtracts. The factor is read only by the supersonic model's NACA 1307 split.
- **Translated:** under `FinNormalForceSupersonic`, `fin_cna1` takes the analytic branch from `ss_bridge_top_mach` (sqrt(1 + 1/AR^2), clamped to Mach 1.2 to 1.5) and bridges from Mach 0.9 to there on the branch's value and its analytic slope (`ss_supersonic_cna_slope`). The bridge's inverted system depends only on its top, so the last one is kept. No term list or layout moved.
- **Held to engine-java:** the Java goldens were rewritten and the kernel matches them. No recorded flight or batch answer moved.
- **Scorecard:** the gate scores the MMRocket model as flown (`setAeroModel('mmrocket')`) in place of separate Kbf and supersonic gates.

## Joint-angle ogive wave drag and the stubby ogive floor (2026-12-12)

- **Rule:** where upstream OpenRocket and mmrocket-sim disagree, the classic model follows upstream and the MMRocket model follows mmrocket-sim.
- **Translated:** a new term, `Term::OgiveJointSlope`, which `rogersKbf` and `supersonicAero` replace. Under it an ogive builds its wave drag from `joint_sinphi`, the measured slope over the aft 1 % (a new `BodyAero` field, layout version 19), in place of upstream's cone of the same length and base and its zero for a tangent ogive (`wave_sinphi` and `NoseTable::build` in `kernel/src/aero/body_drag.rs`). With it and `NosePressureFloor`, an ogive nose takes the stubby-nose floor at every tabulated Mach.
- **Held to engine-java:** the Java goldens were rewritten and every aero figure matches to 1.1e-12. The recorded batch answers moved on seven rockets and were re-recorded; the flight goldens did not move. astra's scorecards match engine-java's, 29 classic and 79 MMRocket of 178.
