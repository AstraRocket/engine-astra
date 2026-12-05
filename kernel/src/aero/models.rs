//! The alternative aero models as named term replacements (docs/ENGINE_REWRITE.md, "Alternative models"). Each
//! model is a name and the terms it replaces; a term asks the selected set whether it is replaced, and with no model
//! selected every term is plain Barrowman, as OpenRocket's calculators are with their flags off.
//!
//! | model              | OpenRocket                                                          |
//! | ------------------ | ------------------------------------------------------------------- |
//! | `rogersKbf`        | RASAeroStabilityCalculator / RASAeroDragCalculator.setRogersKbf      |
//! | `supersonicAero`   | RASAeroStabilityCalculator / RASAeroDragCalculator.setSupersonicAero |
//! | `stubbyNoseFloor`  | RASAeroDragCalculator.setStubbyNoseFloor                             |
use crate::layout::{MODEL_ROGERS_KBF, MODEL_STUBBY_NOSE_FLOOR, MODEL_SUPERSONIC_AERO};

/// A term a model can replace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Term {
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
    /// FinSetCalc.thicknessWave and sweepWaveFactor: the transonic peak and the leading-edge fade.
    FinThicknessWave,
    /// SymmetricComponentCalc: Prandtl-Meyer boattail wave drag.
    BoattailWave,
    /// SymmetricComponentCalc.calculateFleemanNoseInterpolator: ogive nose wave drag from Fleeman.
    NoseOgiveWave,
    /// SymmetricComponentCalc.calculatePressureCD: nose wave drag past the Mach table.
    NoseWaveBeyondTable,
    /// SymmetricComponentCalc.applyStubbyNoseFloor.
    NosePressureFloor,
    /// RASAeroDragCalculator.turbulentCompressibility: the Van Driest II fade.
    FrictionCompressibility,
    /// RASAeroDragCalculator.effectiveBaseCD: the 1.2/M² cap.
    BaseDragCap,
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
    terms: u32,
}

impl ModelSet {
    /// The set for these model ids; None when one is not in the registry.
    pub fn from_ids(ids: &[u32]) -> Option<Self> {
        let mut terms = 0;
        for id in ids {
            let def = REGISTRY.iter().find(|d| d.id == *id)?;
            for t in def.replaces {
                terms |= 1 << (*t as u8);
            }
        }
        Some(Self { terms })
    }

    /// Whether a selected model replaces this term.
    pub fn replaces(&self, t: Term) -> bool {
        self.terms & (1 << (t as u8)) != 0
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
    fn an_unknown_model_is_refused_and_names_are_unique() {
        assert_eq!(ModelSet::from_ids(&[99]), None);
        for (i, a) in REGISTRY.iter().enumerate() {
            for b in &REGISTRY[i + 1..] {
                assert!(a.id != b.id && a.name != b.name);
            }
        }
    }
}
