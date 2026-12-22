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
//! | `rasaeroCrossflow` | none: RASAero II's viscous crossflow (aero_1.ag_1642), astra's own   |
//! | `rasaeroNewtonianFins` | none: RASAero II's modified Newtonian fins (aero_3.d_3256), astra's own |
//! | `rasaeroFinPressure` | none: RASAero II's supersonic fin wave and edge drag (aero_2.a_2646), astra's own |
//! | `rasaeroRailGuide` | none: RASAero II's rail guide drag (aero_3.b_3458), astra's own |
//! | `rasaeroFriction` | none: RASAero II's skin friction, body form factor and fin profile drag (aero_1.c_1471, aero_2.a_2471), astra's own |
//! | `rasaeroBaseDrag` | none: RASAero II's body and fin trailing-edge base drag (aero_3.c_3619, aero_3.m_3435, aero_2.a_2727), astra's own |
//! | `rasaeroNoseWave` | none: RASAero II's nose wave drag fits (aero_2.g_1723), astra's own |
//! | `rasaeroTransitions` | none: RASAero II's flare and boat-tail drag (aero_2.c_2207, aero_2.a_2351), astra's own |
//! | `rasaeroModifiedBarrowman` | none: RASAero II's Modified Barrowman nose, flare and fins below Mach 1 (aero_2.a_1839, aero_2.d_2829), astra's own |
//! | `rasaeroSupersonicLift` | none: RASAero II's supersonic nose, flare, boat-tail and fin lift charts (aero_2.c_1857, aero_3.e_2883), astra's own |
use crate::layout::{
    MODEL_RASAERO_BASE_DRAG, MODEL_RASAERO_CROSSFLOW, MODEL_RASAERO_FIN_PRESSURE,
    MODEL_RASAERO_FRICTION, MODEL_RASAERO_MODIFIED_BARROWMAN, MODEL_RASAERO_NEWTONIAN_FINS,
    MODEL_RASAERO_NOSE_WAVE, MODEL_RASAERO_RAIL_GUIDE, MODEL_RASAERO_SUPERSONIC_LIFT,
    MODEL_RASAERO_TRANSITIONS, MODEL_ROGERS_KBF, MODEL_STUBBY_NOSE_FLOOR, MODEL_SUPERSONIC_AERO,
};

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
    /// SymmetricComponentCalc: Prandtl-Meyer boattail wave drag.
    BoattailWave,
    /// SymmetricComponentCalc.calculateFleemanNoseInterpolator: ogive nose wave drag from Fleeman.
    NoseOgiveWave,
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
    /// Body lift at angle of attack (`body::body_lift_k`): RASAero II's viscous crossflow `eta Cdc` in place of Galejs'
    /// constant 1.1.
    BodyLift,
    /// A fin's lift above its supersonic leading-edge Mach (`fin::newtonian_fin`): RASAero II's modified Newtonian fin
    /// where its nose moment beats the linear fin's.
    FinNewtonian,
    /// A fin's pressure drag from Mach 0.9 (`fin::rasaero_fin_pressure`): RASAero II's supersonic wave and leading-edge
    /// drag, bridged from the model's own across Mach 0.9 to 1.05.
    FinSupersonicPressure,
    /// A rail button's pressure drag (`tube_fin::button_pressure_cd`): RASAero II's rail guide drag on the set's
    /// diameter times height (`tube_fin::rasaero_button_pressure_cd`).
    ButtonPressure,
    /// Body normal force and CP: slender-body CNa and CP for a changing radius (`body::body_cp`); RASAero II's
    /// Modified Barrowman nose and flare below Mach 1 (`rasaero::modified_barrowman_body`).
    BodyNormalForce,
    /// A body part's skin friction over its wetted area (`body_drag::friction_cd`) and the airframe's form factor:
    /// RASAero II's body friction with Hoerner's form factor below Mach 1 (`rasaero::body_form_factor`).
    BodyFriction,
    /// A nose's pressure drag over Mach, the table built once per nose (`body_drag::NoseTable::build`): RASAero II's
    /// nose wave drag fits, none below Mach 0.9 (`rasaero::nose_wave_cd`).
    NosePressure,
    /// A shoulder's or a boattail's pressure drag (`body_drag::pressure_cd`): RASAero II's flare and boat-tail drag,
    /// none below Mach 0.9 (`rasaero::flare_wave_cd`, `rasaero::boattail_cd`).
    BodyPressure,
    /// Fin-fin interference by fin count (`fin::fin_set_terms`): RASAero II's Modified Barrowman fin count factor
    /// below Mach 1 (`rasaero::modified_barrowman_fin_count`).
    FinFinInterference,
    /// A fin set's skin friction (`fin::friction_cd`): RASAero II's fin profile and interference friction
    /// (`rasaero::fin_friction_cd`).
    FinFriction,
    /// A fin's base drag at a blunt trailing edge (`fin::base_cd`): RASAero II's trailing-edge base drag
    /// (`rasaero::fin_base_cd`).
    FinBase,
    /// The skin-friction coefficient of Reynolds number and Mach (`drag::friction_coefficient`): RASAero II's
    /// laminar, transitional and roughness-limited coefficient (`rasaero::skin_friction`).
    SkinFriction,
    /// A body's base drag (`drag::body_base_cd`): Hoerner's subsonic base drag on the body's friction and RASAero II's
    /// supersonic base pressure (`rasaero::body_base_cd`).
    BodyBase,
    /// A body part's normal force and CP from Mach 0.9 (`body::body_cp`): RASAero II's supersonic nose, flare and
    /// boat-tail charts, joined to the subsonic part across Mach 0.9 to 1.05 (`rasaero::supersonic_body`).
    BodySupersonicLift,
    /// A fin's normal force and CP from Mach 0.9 (`fin::fin_forces_from`): RASAero II's supersonic fin charts on the
    /// boundary-layer-reduced panel, joined to the model's own fin across Mach 0.9 to 1.05 (`rasaero::supersonic_fin`).
    FinSupersonicLift,
    /// A fin's normal force and CP below Mach 1.05 (`fin::fin_forces_from`): RASAero II's Modified Barrowman fin,
    /// incompressible, with its full body carryover at the root's quarter chord (`rasaero::modified_barrowman_fin`).
    FinSubsonicLift,

    // Slots: every other calculation, at the function named.
    /// An isolated fin's CNa below Mach 1.5, subsonic and transonic (`fin::fin_cna1`).
    FinNormalForce,
    /// A fin's CP along its mean aerodynamic chord (`cp_pos::cp_pos`).
    FinCenterOfPressure,
    /// The scalar body-fin interference factor where NACA 1307 does not apply (`fin::body_fin_interference_factor`).
    FinBodyInterferenceScalar,
    /// A fin's roll forcing from cant and its roll damping (`fin::fin_forces_from`, `fin::damping_moment`).
    FinRoll,
    /// A fin's leading- and trailing-edge pressure drag (`fin::pressure_cd`).
    FinPressure,
    /// A tube fin's Ribner CNa, CP and roll (`tube_fin::tube_fin_forces`).
    TubeFinNormalForce,
    /// A tube fin set's skin friction (`tube_fin::tube_fin_friction_cd`).
    TubeFinFriction,
    /// A tube fin set's pressure drag (`tube_fin::tube_fin_pressure_cd`).
    TubeFinPressure,
    /// The pipe-flow pressure drag through a launch lug or a tube (`tube_fin::tube_pressure_cd`).
    LugPressure,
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
    pub const ALL: [Term; 49] = [
        Term::FinNormalForceSupersonic,
        Term::FinBodyInterference,
        Term::FinBodyCarryover,
        Term::NoseNormalForceGrowth,
        Term::FinInterferenceDrag,
        Term::FinSectionPressure,
        Term::FinThicknessWave,
        Term::BoattailWave,
        Term::NoseOgiveWave,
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
        Term::BodyLift,
        Term::FinNewtonian,
        Term::FinSupersonicPressure,
        Term::ButtonPressure,
        Term::BodyNormalForce,
        Term::BodyFriction,
        Term::NosePressure,
        Term::BodyPressure,
        Term::FinFinInterference,
        Term::FinFriction,
        Term::FinBase,
        Term::SkinFriction,
        Term::BodyBase,
        Term::BodySupersonicLift,
        Term::FinSupersonicLift,
        Term::FinSubsonicLift,
        Term::FinNormalForce,
        Term::FinCenterOfPressure,
        Term::FinBodyInterferenceScalar,
        Term::FinRoll,
        Term::FinPressure,
        Term::TubeFinNormalForce,
        Term::TubeFinFriction,
        Term::TubeFinPressure,
        Term::LugPressure,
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
                | Term::BoattailWave
                | Term::NoseOgiveWave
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
                | Term::BodyLift
                | Term::FinNewtonian
                | Term::FinSupersonicPressure
                | Term::ButtonPressure
                | Term::BodyNormalForce
                | Term::BodyFriction
                | Term::NosePressure
                | Term::BodyPressure
                | Term::FinFinInterference
                | Term::FinFriction
                | Term::FinBase
                | Term::SkinFriction
                | Term::BodyBase
                | Term::BodySupersonicLift
                | Term::FinSupersonicLift
                | Term::FinSubsonicLift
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
            Term::BaseDragFloor,
            Term::OgiveJointSlope,
            Term::BodyBaseLevel,
            Term::PitchYawDamping,
            Term::InlinePodBase,
            Term::CurvePointTime,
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
        ],
    },
    ModelDef {
        id: MODEL_STUBBY_NOSE_FLOOR,
        name: "stubbyNoseFloor",
        replaces: &[Term::NosePressureFloor],
    },
    ModelDef {
        id: MODEL_RASAERO_CROSSFLOW,
        name: "rasaeroCrossflow",
        replaces: &[Term::BodyLift],
    },
    ModelDef {
        id: MODEL_RASAERO_NEWTONIAN_FINS,
        name: "rasaeroNewtonianFins",
        replaces: &[Term::FinNewtonian],
    },
    ModelDef {
        id: MODEL_RASAERO_FIN_PRESSURE,
        name: "rasaeroFinPressure",
        replaces: &[Term::FinSupersonicPressure],
    },
    ModelDef {
        id: MODEL_RASAERO_RAIL_GUIDE,
        name: "rasaeroRailGuide",
        replaces: &[Term::ButtonPressure],
    },
    ModelDef {
        id: MODEL_RASAERO_FRICTION,
        name: "rasaeroFriction",
        replaces: &[Term::SkinFriction, Term::BodyFriction, Term::FinFriction],
    },
    ModelDef {
        id: MODEL_RASAERO_BASE_DRAG,
        name: "rasaeroBaseDrag",
        replaces: &[Term::BodyBase, Term::FinBase],
    },
    ModelDef {
        id: MODEL_RASAERO_NOSE_WAVE,
        name: "rasaeroNoseWave",
        replaces: &[Term::NosePressure],
    },
    ModelDef {
        id: MODEL_RASAERO_TRANSITIONS,
        name: "rasaeroTransitions",
        replaces: &[Term::BodyPressure],
    },
    ModelDef {
        id: MODEL_RASAERO_MODIFIED_BARROWMAN,
        name: "rasaeroModifiedBarrowman",
        replaces: &[
            Term::BodyNormalForce,
            Term::FinFinInterference,
            Term::FinSubsonicLift,
        ],
    },
    ModelDef {
        id: MODEL_RASAERO_SUPERSONIC_LIFT,
        name: "rasaeroSupersonicLift",
        replaces: &[Term::BodySupersonicLift, Term::FinSupersonicLift],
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
