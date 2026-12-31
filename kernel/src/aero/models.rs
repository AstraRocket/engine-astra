//! The alternative aero models as named term replacements (README.md, "Extension points"). Each
//! model is a name and the terms it replaces; a term asks the selected set whether it is replaced, and with no model
//! selected every term is plain Barrowman, as OpenRocket's calculators are with their flags off.
//!
//! Every aerodynamic calculation is a term, named for the function that holds it. A term with a replacement asks the
//! selected set at its call site (`Term::has_replacement`); the others are slots: to replace one, write the
//! alternative beside its function, branch on `m.replaces(Term::X)` at the call site named here, list it in
//! `has_replacement`, and name it in a model. A model may list only terms that have a replacement (tested below).
//!
//! | model              | OpenRocket                                                          |
//! | ------------------ | ------------------------------------------------------------------- |
//! | `rogersKbf`        | RASAeroStabilityCalculator / RASAeroDragCalculator.setRogersKbf      |
//! | `supersonicAero`   | RASAeroStabilityCalculator / RASAeroDragCalculator.setSupersonicAero |
//! | `stubbyNoseFloor`  | RASAeroDragCalculator.setStubbyNoseFloor                             |
use crate::layout::{MODEL_ROGERS_KBF, MODEL_STUBBY_NOSE_FLOOR, MODEL_SUPERSONIC_AERO};

/// A term a model can replace. The slots are named but not yet read outside the tests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum Term {
    // Terms with a replacement.
    /// FinSetCalc.calculateFinCNa1 above Mach 1.5: analytic Busemann terms scaled to 2D theory.
    FinNormalForceSupersonic,
    /// FinSetCalc body-fin interference: NACA 1307's exact slender-body split with the afterbody weight.
    FinBodyInterference,
    /// FinSetCalc: the Rogers Kbf body carryover at the root quarter chord.
    FinBodyCarryover,
    /// SymmetricComponentCalc: a nose's CNa growing with Mach above 1.
    NoseNormalForceGrowth,
    /// FinSetCalc.calculateFrictionCD: fin-in-body interference drag.
    FinInterferenceDrag,
    /// FinSetCalc.sectionPressureCD: drag per airfoil section.
    FinSectionPressure,
    /// FinSetCalc.thicknessWave and its thickness-corrected beta: the transonic peak, and the sweep law's beta.
    FinThicknessWave,
    /// FinSetCalc.calculatePressureCD: an airfoil cross section that names no section takes its thickness wave drag in
    /// place of the blunt leading edge's pressure drag.
    FinSharpAirfoilWave,
    /// SymmetricComponentCalc: Prandtl-Meyer boattail wave drag.
    BoattailWave,
    /// SymmetricComponentCalc.calculateFleemanNoseInterpolator: ogive nose wave drag from Fleeman.
    NoseOgiveWave,
    /// SymmetricComponentCalc.kbfSubsonicNose: Kbf without the supersonic model takes the Fleeman ogive wave drag too,
    /// and keeps its joint-slope curve to Mach 0.8, blended into the Fleeman one by Mach 1.
    NoseOgiveWaveBlend,
    /// SymmetricComponentCalc.calculatePressureCD: nose wave drag past the Mach table.
    NoseWaveBeyondTable,
    /// SymmetricComponentCalc.applyStubbyNoseFloor.
    NosePressureFloor,
    /// RASAeroDragCalculator.turbulentCompressibility: the fade into a second engineering fit above Mach 3.5.
    FrictionCompressibility,
    /// RASAeroDragCalculator.effectiveBaseCD: the 1.2/M² cap.
    BaseDragCap,
    /// RASAeroDragCalculator.effectiveBaseCD: the NASA TR R-100 floor, Mach 1.3 to 4.0.
    BaseDragFloor,
    /// SymmetricComponentCalc.waveSinphi: an ogive's wave drag from its measured joint slope, the tangent ogive's
    /// included, in place of upstream's cone of the same length and base.
    OgiveJointSlope,
    /// RASAeroDragCalculator.bodyBaseCD: the measured level of an exposed body base below Mach 1.05.
    BodyBaseLevel,
    /// RASAeroDragCalculator.bodyBaseCD: the cube-law base behind a gentle boat tail above Mach 1.05.
    BoatTailBase,
    /// Pitch and yaw damping moments (`damping::damping_moments`): RASAeroStabilityCalculator.linearDampingMoment added.
    PitchYawDamping,
    /// RASAeroDragCalculator.baseCoverRadius and wakeNozzleArea: the bases of a centerline with in-line pods, by station
    /// (`front::aero::inline_pods`, at compile time).
    InlinePodBase,
    /// BasicEventSimulationEngine's thrust curve points queued from a motor's ignition, where upstream queues them at
    /// the motor's own times (`sim::flight::dispatch`). Not an aerodynamic calculation, but it goes with the models.
    CurvePointTime,
    /// mmrocket-sim's tail-off: a burning motor with a published throat fades its pressure thrust and its base-drag
    /// relief to zero by the end of its burn, where upstream stops them in one step (`sim::motor::tailoff`). Not an
    /// aerodynamic calculation either.
    NozzleTailoff,
    /// mmrocket-sim's vented canopy: a parachute's spill hole scales its Cd by the canopy area left, 1 - (h/D)^2, the
    /// hole capped at 0.95 D (`tree/canopyVent.ts`, `engineTree`), where upstream has no spill hole and flies the whole
    /// canopy's Cd (`front::aero::compile`). Not an aerodynamic calculation of the airframe.
    CanopySpillHole,
    /// mmrocket-sim's tumbling rule (their TUMBLE-GATE-1): the tumble detector's verdict is set aside for an airframe
    /// whose CP stays behind its CG nearly head-on and broadside, in eight roll planes, while no motor thrusts; it
    /// keeps flying nose first, where upstream hands it to the tumble descent (`sim::flight::checks`). A rule about
    /// flight events, not an aerodynamic calculation.
    TumbleGate,

    // Slots: every other calculation, at the function named.
    /// Body normal force and CP: slender-body CNa and CP for a changing radius (`body::body_cp`).
    BodyNormalForce,
    /// Body lift at angle of attack, Galejs (`body::lift_cp`).
    BodyLift,
    /// A body part's skin friction over its wetted area (`body_drag::friction_cd`).
    BodyFriction,
    /// A nose's pressure drag over Mach, the table built once per nose (`body_drag::NoseTable::build`).
    NosePressure,
    /// A shoulder's or a boattail's pressure drag (`body_drag::pressure_cd`).
    BodyPressure,
    /// An isolated fin's CNa below Mach 1.5, subsonic and transonic (`fin::fin_cna1`).
    FinNormalForce,
    /// A fin's CP along its mean aerodynamic chord (`cp_pos::cp_pos`).
    FinCenterOfPressure,
    /// Fin-fin interference by fin count (`fin::fin_set_terms`).
    FinFinInterference,
    /// The scalar body-fin interference factor where NACA 1307 does not apply (`fin::body_fin_interference_factor`).
    FinBodyInterferenceScalar,
    /// A fin's roll forcing from cant and its roll damping (`fin::fin_forces_from`, `fin::damping_moment`).
    FinRoll,
    /// A fin set's skin friction (`fin::friction_cd`).
    FinFriction,
    /// A fin's leading- and trailing-edge pressure drag (`fin::pressure_cd`).
    FinPressure,
    /// A fin's base drag at a blunt trailing edge (`fin::base_cd`).
    FinBase,
    /// A tube fin's Ribner CNa, CP and roll (`tube_fin::tube_fin_forces`).
    TubeFinNormalForce,
    /// A tube fin set's skin friction (`tube_fin::tube_fin_friction_cd`).
    TubeFinFriction,
    /// A tube fin set's pressure drag (`tube_fin::tube_fin_pressure_cd`).
    TubeFinPressure,
    /// The pipe-flow pressure drag through a launch lug or a tube (`tube_fin::tube_pressure_cd`).
    LugPressure,
    /// A rail button's pressure drag (`tube_fin::button_pressure_cd`).
    ButtonPressure,
    /// The skin-friction coefficient of Reynolds number and Mach (`drag::friction_coefficient`).
    SkinFriction,
    /// The roughness correction of Mach (`drag::roughness_correction`).
    Roughness,
    /// The stagnation pressure coefficient of Mach (`drag::stagnation_cd`).
    StagnationPressure,
    /// The base pressure coefficient of Mach (`drag::base_cd`).
    BasePressure,
    /// The axial share of the drag at angle of attack (`drag::axial_cd`).
    AxialDrag,
}

impl Term {
    /// Every term, in declaration order.
    #[cfg(test)]
    pub const ALL: [Term; 48] = [
        Term::FinNormalForceSupersonic,
        Term::FinBodyInterference,
        Term::FinBodyCarryover,
        Term::NoseNormalForceGrowth,
        Term::FinInterferenceDrag,
        Term::FinSectionPressure,
        Term::FinThicknessWave,
        Term::FinSharpAirfoilWave,
        Term::BoattailWave,
        Term::NoseOgiveWave,
        Term::NoseOgiveWaveBlend,
        Term::NoseWaveBeyondTable,
        Term::NosePressureFloor,
        Term::FrictionCompressibility,
        Term::BaseDragCap,
        Term::BaseDragFloor,
        Term::OgiveJointSlope,
        Term::BodyBaseLevel,
        Term::BoatTailBase,
        Term::PitchYawDamping,
        Term::InlinePodBase,
        Term::CurvePointTime,
        Term::NozzleTailoff,
        Term::CanopySpillHole,
        Term::TumbleGate,
        Term::BodyNormalForce,
        Term::BodyLift,
        Term::BodyFriction,
        Term::NosePressure,
        Term::BodyPressure,
        Term::FinNormalForce,
        Term::FinCenterOfPressure,
        Term::FinFinInterference,
        Term::FinBodyInterferenceScalar,
        Term::FinRoll,
        Term::FinFriction,
        Term::FinPressure,
        Term::FinBase,
        Term::TubeFinNormalForce,
        Term::TubeFinFriction,
        Term::TubeFinPressure,
        Term::LugPressure,
        Term::ButtonPressure,
        Term::SkinFriction,
        Term::Roughness,
        Term::StagnationPressure,
        Term::BasePressure,
        Term::AxialDrag,
    ];

    /// Whether the term's call site asks the selected set, so a model naming it changes what is computed.
    #[cfg(test)]
    pub const fn has_replacement(self) -> bool {
        matches!(
            self,
            Term::FinNormalForceSupersonic
                | Term::FinBodyInterference
                | Term::FinBodyCarryover
                | Term::NoseNormalForceGrowth
                | Term::FinInterferenceDrag
                | Term::FinSectionPressure
                | Term::FinThicknessWave
                | Term::FinSharpAirfoilWave
                | Term::BoattailWave
                | Term::NoseOgiveWave
                | Term::NoseOgiveWaveBlend
                | Term::NoseWaveBeyondTable
                | Term::NosePressureFloor
                | Term::FrictionCompressibility
                | Term::BaseDragCap
                | Term::BaseDragFloor
                | Term::OgiveJointSlope
                | Term::BodyBaseLevel
                | Term::BoatTailBase
                | Term::PitchYawDamping
                | Term::InlinePodBase
                | Term::CurvePointTime
                | Term::NozzleTailoff
                | Term::CanopySpillHole
                | Term::TumbleGate
        )
    }
}

/// One model: its id in the model buffer, its name, and the terms it replaces.
pub struct ModelDef {
    pub id: u32,
    /// Only the tests read it: the buffer names a model by its id.
    #[cfg_attr(not(test), allow(dead_code))]
    pub name: &'static str,
    pub replaces: &'static [Term],
}

/// Every model the kernel knows.
pub const REGISTRY: &[ModelDef] = &[
    ModelDef {
        id: MODEL_ROGERS_KBF,
        name: "rogersKbf",
        replaces: &[
            Term::FinBodyCarryover,
            Term::FinInterferenceDrag,
            Term::FinSectionPressure,
            Term::FinSharpAirfoilWave,
            Term::NoseOgiveWaveBlend,
            Term::BaseDragFloor,
            Term::OgiveJointSlope,
            Term::BodyBaseLevel,
            Term::PitchYawDamping,
            Term::InlinePodBase,
            Term::CurvePointTime,
            Term::NozzleTailoff,
            Term::CanopySpillHole,
            Term::TumbleGate,
        ],
    },
    ModelDef {
        id: MODEL_SUPERSONIC_AERO,
        name: "supersonicAero",
        replaces: &[
            Term::FinNormalForceSupersonic,
            Term::FinBodyInterference,
            Term::NoseNormalForceGrowth,
            Term::FinInterferenceDrag,
            Term::FinSectionPressure,
            Term::FinThicknessWave,
            Term::FinSharpAirfoilWave,
            Term::BoattailWave,
            Term::NoseOgiveWave,
            Term::NoseWaveBeyondTable,
            Term::FrictionCompressibility,
            Term::BaseDragCap,
            Term::BaseDragFloor,
            Term::OgiveJointSlope,
            Term::BodyBaseLevel,
            Term::BoatTailBase,
            Term::PitchYawDamping,
            Term::InlinePodBase,
            Term::CurvePointTime,
            Term::NozzleTailoff,
            Term::CanopySpillHole,
            Term::TumbleGate,
        ],
    },
    ModelDef {
        id: MODEL_STUBBY_NOSE_FLOOR,
        name: "stubbyNoseFloor",
        replaces: &[Term::NosePressureFloor],
    },
];

/// The selected models, as the set of terms they replace.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelSet {
    terms: u64,
}

impl ModelSet {
    /// The set for these model ids; None when one is not in the registry.
    pub fn from_ids(ids: &[u32]) -> Option<Self> {
        let mut terms = 0;
        for id in ids {
            let def = REGISTRY.iter().find(|d| d.id == *id)?;
            for t in def.replaces {
                terms |= 1u64 << (*t as u8);
            }
        }
        Some(Self { terms })
    }

    /// Whether a selected model replaces this term.
    pub fn replaces(&self, t: Term) -> bool {
        self.terms & (1u64 << (t as u8)) != 0
    }

    #[cfg(test)]
    pub fn of(ids: &[u32]) -> Self {
        Self::from_ids(ids).expect("known model ids")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_model_replaces_nothing() {
        let none = ModelSet::default();
        assert!(!none.replaces(Term::FinBodyCarryover) && !none.replaces(Term::BaseDragCap));
    }

    #[test]
    fn models_combine_and_share_terms() {
        let both = ModelSet::of(&[MODEL_ROGERS_KBF, MODEL_SUPERSONIC_AERO]);
        assert!(both.replaces(Term::FinBodyCarryover) && both.replaces(Term::FinBodyInterference));
        assert!(ModelSet::of(&[MODEL_ROGERS_KBF]).replaces(Term::FinInterferenceDrag));
        assert!(ModelSet::of(&[MODEL_SUPERSONIC_AERO]).replaces(Term::FinInterferenceDrag));
        assert!(!ModelSet::of(&[MODEL_STUBBY_NOSE_FLOOR]).replaces(Term::FinInterferenceDrag));
    }

    #[test]
    fn every_term_fits_the_set_and_a_model_names_only_terms_with_a_replacement() {
        for (i, t) in Term::ALL.iter().enumerate() {
            assert_eq!(*t as usize, i, "Term::ALL is in declaration order");
        }
        assert!(Term::ALL.len() <= 64);
        for def in REGISTRY {
            for t in def.replaces {
                assert!(
                    t.has_replacement(),
                    "{} names {:?}, which has no replacement",
                    def.name,
                    t
                );
            }
        }
    }

    #[test]
    fn an_unknown_model_is_refused_and_names_are_unique() {
        assert_eq!(ModelSet::from_ids(&[99]), None);
        for (i, a) in REGISTRY.iter().enumerate() {
            for b in &REGISTRY[i + 1..] {
                assert!(a.id != b.id && a.name != b.name);
            }
        }
    }
}
