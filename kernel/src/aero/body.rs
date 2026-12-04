//! SymmetricComponentCalc's non-axial terms: slender-body CNa and CP for a changing radius, Galejs body lift, and the
//! opt-in supersonic nose growth.
use super::conditions::Conditions;
use super::math::{average, jmin, pow2};
use super::models::{ModelSet, Term};
use crate::layout::{BodyAero, NOSE_CONICAL, NOSE_NONE};
use core::f64::consts::PI;

/// SymmetricComponentCalc.BODY_LIFT_K.
const BODY_LIFT_K: f64 = 1.1;

/// getLiftCP: body lift at the planform center, weight sin(aoa)^2 / aoa per reference area.
fn lift_cp(b: &BodyAero, c: &Conditions) -> (f64, f64) {
    let mut mul = 1.0;
    if c.mach < 0.05 && c.aoa > PI / 4.0 {
        mul = pow2(c.mach / 0.05);
    }
    (
        b.planform_center,
        mul * BODY_LIFT_K * b.planform_area / c.ref_area * c.sin_aoa * c.sinc_aoa,
    )
}

/// The CP (x in the part's frame, weight CNa) that calculateNonaxialForces sets. CN is the stored CP's weight times
/// the angle of attack, so the caller derives it after storing.
pub fn body_cp(b: &BodyAero, c: &Conditions, m: &ModelSet) -> (f64, f64) {
    let mut cna_eff = b.cna;
    if m.replaces(Term::NoseNormalForceGrowth) && b.is_tube == 0 && b.nose_shape != NOSE_NONE {
        let m = c.mach;
        if m > 1.0 {
            let g = if b.nose_shape == NOSE_CONICAL {
                0.10
            } else {
                0.07
            };
            cna_eff = b.cna * (1.0 + g * (jmin(m, 5.0) - 1.0));
        }
    }
    let (lx, lw) = lift_cp(b, c);
    if b.is_tube != 0 {
        return (lx, lw);
    }
    average(b.cp, cna_eff * c.sinc_aoa / c.ref_area, lx, lw)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{MODEL_SUPERSONIC_AERO, NOSE_OTHER};

    fn nose() -> BodyAero {
        BodyAero {
            is_tube: 0,
            nose_shape: NOSE_OTHER,
            cna: 2.0 * PI * pow2(0.025),
            cp: 0.07,
            planform_area: 0.005,
            planform_center: 0.09,
            ..BodyAero::default()
        }
    }

    fn at(mach: f64, aoa: f64) -> Conditions {
        let mut c = Conditions::new(0.05, PI * pow2(0.025));
        c.set_mach(mach);
        c.set_aoa(aoa);
        c
    }

    #[test]
    fn a_nose_at_zero_angle_is_the_slender_body_value() {
        let (x, w) = body_cp(&nose(), &at(0.3, 0.0), &ModelSet::default());
        assert_eq!(x, 0.07);
        assert_eq!(w, 2.0 * PI * pow2(0.025) / (PI * pow2(0.025)));
    }

    #[test]
    fn body_lift_moves_the_cp_aft_with_angle() {
        let (x, _) = body_cp(&nose(), &at(0.3, 0.2), &ModelSet::default());
        assert!(x > 0.07 && x < 0.09);
        let tube = BodyAero {
            is_tube: 1,
            ..nose()
        };
        assert_eq!(
            body_cp(&tube, &at(0.3, 0.0), &ModelSet::default()),
            (0.09, 0.0)
        );
    }

    #[test]
    fn supersonic_aero_grows_a_nose_above_mach_one() {
        let classic = body_cp(&nose(), &at(3.0, 0.0), &ModelSet::default()).1;
        let grown = body_cp(
            &nose(),
            &at(3.0, 0.0),
            &ModelSet::of(&[MODEL_SUPERSONIC_AERO]),
        )
        .1;
        assert_eq!(
            grown,
            nose().cna * (1.0 + 0.07 * (3.0 - 1.0)) / (PI * pow2(0.025))
        );
        assert!(grown > classic);
    }
}
