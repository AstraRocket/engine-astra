# mmrocket-sim reviews: astra's translations

What astra translated from each mmrocket-sim review into its own terms. What the OpenRocket backends took or skipped from the same review is recorded with them, in `engine-java/extract/MMROCKET-SIM`; this file holds only astra's side. Each departure from desktop OpenRocket is in [DIVERGENCE.md](./DIVERGENCE.md).

## Published nozzle exits (2026-10-01)

- **Taken by the host:** their published AeroTech and Loki nozzle exits (`packages/app/src/data/nozzles.json`), matched to the host's motor catalog by maker, designation and casing. The data belongs to the host; astra reads a motor's exit from the design it is handed.
- **Translated:** astra flies a motor's published exit only on the MMRocket model, and only when its stage leaves the exit blank and the motor has no exit of its own (`resolve_nozzle` in `kernel/src/front/design.rs`); a typed stage exit wins, then the motor's own (desktop OpenRocket's per-motor exit, on every model). The exit is per motor, not a stage total, and counts only while its motor thrusts (`nozzle_areas`), so their unlit-motor Batch fix has nothing to land on.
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

## Body base level, linear pitch and yaw damping, and the boat-tail base (2026-12-15)

- **Translated:** two new terms and one that was a slot. `Term::BodyBaseLevel` holds an exposed body base below Mach 1.05 to the measured level, and `Term::BoatTailBase` scales the base behind a tail of 16° or less above Mach 1.05 (both in `drag::body_base_cd`). `Term::PitchYawDamping` now has a replacement that adds the linear rotary damping after the capped quadratic term (`damping::linear_damping_moment`). `rogersKbf` replaces `BodyBaseLevel` and `PitchYawDamping`; `supersonicAero` replaces all three. Classic replaces none of them.
- **Translated:** the damping needs the sum of CNa, CNa·x and CNa·x² over every instance, which the non-axial pass now keeps (`CnaMoments` in `kernel/src/aero/mod.rs`). No layout moved.
- **Held to engine-java:** the Java goldens were rewritten. The 221 designs that fly neither flag kept every answer; the designs that moved fly one, and every aero figure matches to 1.1e-12. One unstable sustainer's late events differ, as they do between OpenRocket's own builds ([DIVERGENCE.md](./DIVERGENCE.md), "An unstable sustainer has no settled event list"). The eight recorded batch answers moved and were re-recorded; the flight goldens did not move.
- **Scorecard:** astra scores 29 classic and 89 MMRocket of 217, as engine-java does.

## In-line pod bases and a late motor's curve points (2026-12-15)

- **Rule:** mmrocket-sim makes both fixes in every model. Both faults are stock OpenRocket's, so astra makes them only on `rogersKbf` and `supersonicAero`, and Classic keeps OpenRocket's behavior.
- **Translated:** `Term::InlinePodBase` takes its effect when the model is compiled (`kernel/src/front/aero/inline_pods.rs`): what covers a base on a centerline with in-line pods is found by station. The aftmost base takes the nozzle area of its stage and those pods: such a pod's part row names the stage its nozzles exhaust with (`AeroPart.index`, 0 until now for every assembly), so the layout version stays 19.
- **Translated:** `Term::CurvePointTime` queues a motor's thrust curve points from its ignition (`kernel/src/sim/flight/dispatch.rs`). It is not an aerodynamic calculation, but it goes with the models.
- **Held to mmrocket-sim:** `kernel/tests/mmrocket_model.rs` holds 15 designs' base drag, power off and on, to the answers of mmrocket-sim v0.249's shipped engine within 1e-14.
- **Goldens:** three designs' Java goldens moved and three recorded batches, all with the flags on and a motor lit after launch. The flight goldens did not move.

## An airfoil section's base drag, and mmrocket-sim's own answers (2026-12-16)

- **Held to mmrocket-sim:** `kernel/tests/mmrocket_model.rs` holds the MMRocket model to the answers of mmrocket-sim v0.249's shipped engine: the drag, CP and CNa of 249 designs to Mach 5 and the drag of 222 with a nozzle burning within 1e-6, and 11 flights within 1%. `kernel/src/front/aero/mmrocket_forces.rs` holds CN, Cm, roll, and pitch and yaw damping within 2e-6. `npm run goldens:mmrocket` records them.
- **Known difference, excepted since 2026-12-16:** roll forcing and total roll on the 63 designs with canted fins, listed in `goldens/mmrocket-exceptions.json` until mmrocket-sim takes the newer OpenRocket. A listed figure that matches again fails the check until it is taken out. `fin_set_terms` uses newer OpenRocket's wing-incidence factor on both models, as engine-java does, where mmrocket-sim uses `1 + tau`; its forcing is 1.2 to 1.8 times ours.
- **Fixed:** a fin with an airfoil section was charged its cross section's base drag (`fin::base_cd`) on top of `section_pressure_cd`, which already holds the section's base. engine-java had the same fault, so its goldens agreed. `Term::FinSectionPressure` now leaves `base_cd` at zero for such a fin. Classic is unchanged.
- **Goldens:** six designs' Java goldens moved, each with a sectioned fin and a flag on. The flight and batch goldens did not move.

## Custom roughness (2026-12-16)

- **Translated:** their typed surface roughness (e4df54cc), as the part key `roughness` on every model ([DIVERGENCE.md](./DIVERGENCE.md), "astra flies a typed surface roughness"). astra alone carries it; engine-java does not.
- **Not carried:** their 5% of the bore limit on lugs and tube fins, their fallback to the finish for a value out of range (astra refuses it), their `.ork` attribute name, smooth paint as a new part's default, and RASAero's own paint values.

## Kbf alone on an airfoil cross section (2026-12-25)

- **Found:** flying one rocket on mmrocket-sim's shipped engine and on astra with `rogersKbf` on and `supersonicAero` off. The host's MMRocket model sets both, and every recorded comparison used both, so nothing had flown Kbf alone against them.
- **Translated:** since its v0.075 mmrocket-sim gives a fin with an airfoil cross section and no named airfoil section its thickness wave drag under either flag, in place of the blunt leading edge's pressure drag. That is now its own term, `Term::FinSharpAirfoilWave`, which both `rogersKbf` and `supersonicAero` replace (`fin::pressure_cd`). `Term::FinThicknessWave` stays `supersonicAero`'s alone: the wave's shape for a named section. Classic is unchanged, and so is a flight with both flags on.
- **Held to mmrocket-sim:** `kernel/tests/mmrocket_model.rs` holds five designs' fin drag with Kbf alone, from Mach 0.3 to 2.3, to the answers of mmrocket-sim v0.249's shipped engine within 1e-6 (`kernel/tests/mmrocket/kbf_airfoil_fins.json`; v0.262 gives the same figures).
- **Held to engine-java:** it took the same change, and five designs' Java goldens moved, each with Kbf alone and an airfoil cross section. The flight and batch goldens did not move.

## Kbf alone on an ogive nose (2026-12-25)

- **Found:** with the fin change above in, a rocket flown with Kbf alone still had 15% to 20% less drag than mmrocket-sim above Mach 1.3, all of it in the nose.
- **Translated:** since 2026-10-11 mmrocket-sim gives a nose ogive that is not cone-like (shape parameter 0.35 or more) the Fleeman wave drag with Kbf on and its Supersonic model off. That is a new term, `Term::NoseOgiveWaveBlend`, which `rogersKbf` replaces. Such a nose takes the Fleeman bridge from Mach 1 to 1.3 and the Fleeman curve above it; below Mach 1 it keeps the curve Kbf had before to Mach 0.8, then a smoothstep to the Fleeman tail that is whole at Mach 1 (`NoseTable::build` and `pressure_cd` in `kernel/src/aero/body_drag.rs`).
- **Only the MMRocket flags:** Classic replaces neither term and is unchanged. With `supersonicAero` on, `Term::NoseOgiveWave` wins and the nose keeps its pure Fleeman curve at every Mach, so the host's MMRocket model is unchanged too. The flight and batch goldens did not move.
- **Held to mmrocket-sim:** `kernel/tests/mmrocket_model.rs` holds eight noses (four ogives the blend applies to, a stubby and a cone-like ogive, a cone and a von Karman) flown with Kbf alone, from Mach 0.3 to 6, to the answers of mmrocket-sim v0.249's shipped engine within 1e-6 (`kernel/tests/mmrocket/kbf_noses.json`; v0.262 gives the same figures). The largest difference is 4e-15.
- **Held to engine-java:** it took the same change, and four designs' Java goldens moved, each with Kbf alone and an ogive nose.
