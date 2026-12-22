//! SymmetricComponentCalc's non-axial terms: slender-body CNa and CP for a changing radius, Galejs body lift (or
//! RASAero II's viscous crossflow in its place), and the opt-in supersonic nose growth.
use super::conditions::Conditions;
use super::math::{average, jmin, pow2};
use super::models::{ModelSet, Term};
use super::rasaero;
use crate::layout::{BodyAero, NOSE_CONICAL, NOSE_NONE};
use core::f64::consts::PI;

/// SymmetricComponentCalc.BODY_LIFT_K.
const BODY_LIFT_K: f64 = 1.1;

/// The body lift coefficient `body_cp` multiplies the planform by: Galejs' BODY_LIFT_K, or with `Term::BodyLift`
/// replaced RASAero II's viscous crossflow `eta Cdc` (`crossflow_k`). `length` is the aerodynamic length and
/// `kinematic_viscosity` the air's, for the Reynolds number on that length.
pub fn body_lift_k(c: &Conditions, m: &ModelSet, length: f64, kinematic_viscosity: f64) -> f64 {
    if !m.replaces(Term::BodyLift) {
        return BODY_LIFT_K;
    }
    let reynolds = c.velocity() * length / kinematic_viscosity;
    crossflow_k(c.mach, c.sin_aoa, reynolds, length / c.ref_length)
}

/// RASAero II's viscous crossflow (aero_1.ag_1642 and b_874): `eta (L/D) * Cdc (M sin(aoa), Re sin(aoa))`, where
/// `CN = eta Cdc S_plan / A_ref sin(aoa)^2` is the same form as Galejs' with BODY_LIFT_K in its place. RASAero adds it
/// below Mach 0.9 only with Modified Barrowman; here it applies at every Mach, as the body lift it replaces does.
pub fn crossflow_k(mach: f64, sin_aoa: f64, reynolds: f64, fineness: f64) -> f64 {
    let eta = if fineness > 0.0 && fineness.is_finite() {
        0.509 + 0.183 * libm::log10(fineness)
    } else {
        0.509
    };
    eta * crossflow_cd(mach * sin_aoa, reynolds * sin_aoa)
}

/// The crossflow drag coefficient of a circular cylinder by crossflow Mach and crossflow Reynolds number (aero_1.ag_1642).
fn crossflow_cd(mc: f64, rec: f64) -> f64 {
    if mc <= 0.6 {
        if rec >= 200_000.0 {
            if mc <= 0.1 {
                1.2
            } else if mc <= 0.25 {
                1.2 - 0.95 * ((mc - 0.1) / 0.15)
            } else if mc <= 0.4 {
                0.25
            } else if mc <= 0.5 {
                0.25 + 1.107 * ((mc - 0.4) / 0.1)
            } else {
                1.329 - 1.097 * mc + 2.307 * pow2(mc)
            }
        } else if mc <= 0.2 {
            1.2
        } else {
            1.329 - 1.097 * mc + 2.307 * pow2(mc)
        }
    } else if mc <= 0.8 {
        1.5
    } else if mc <= 1.6 {
        -0.5135 * mc * mc * mc + 2.2825 * pow2(mc) - 3.5508 * mc + 3.1381
    } else {
        1.2
    }
}

/// getLiftCP: body lift at the planform center, weight `k` sin(aoa)^2 / aoa per reference area.
fn lift_cp(b: &BodyAero, c: &Conditions, k: f64) -> (f64, f64) {
    let mut mul = 1.0;
    if c.mach < 0.05 && c.aoa > PI / 4.0 {
        mul = pow2(c.mach / 0.05);
    }
    (
        b.planform_center,
        mul * k * b.planform_area / c.ref_area * c.sin_aoa * c.sinc_aoa,
    )
}

/// The CP (x in the part's frame, weight CNa) that calculateNonaxialForces sets. CN is the stored CP's weight times
/// the angle of attack, so the caller derives it after storing. `lift_k` is `body_lift_k`'s, worked out once per
/// evaluation.
pub fn body_cp(b: &BodyAero, c: &Conditions, m: &ModelSet, lift_k: f64) -> (f64, f64) {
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
    let (lx, lw) = lift_cp(b, c, lift_k);
    if b.is_tube != 0 {
        return (lx, lw);
    }
    let mut x = b.cp;
    let supersonic = if m.replaces(Term::BodySupersonicLift) && c.mach > rasaero::SUBSONIC_MACH {
        rasaero::supersonic_body(b, rasaero::supersonic_beta(c.mach))
    } else {
        None
    };
    if let Some((x_ss, cna_ss)) = supersonic {
        // RASAero's straight line from its subsonic part at Mach 0.9 to its supersonic one at 1.05.
        let (x_sub, cna_sub) = if m.replaces(Term::BodyNormalForce) {
            rasaero::modified_barrowman_body(b).unwrap_or((b.cp, b.cna))
        } else {
            (b.cp, b.cna)
        };
        let w = rasaero::subsonic_weight(c.mach);
        x = w * x_sub + (1.0 - w) * x_ss;
        cna_eff = w * cna_sub + (1.0 - w) * cna_ss;
    } else if m.replaces(Term::BodyNormalForce) {
        let w = rasaero::subsonic_weight(c.mach);
        if w > 0.0
            && let Some((x_mb, cna_mb)) = rasaero::modified_barrowman_body(b)
        {
            x = w * x_mb + (1.0 - w) * x;
            cna_eff = w * cna_mb + (1.0 - w) * cna_eff;
        }
    }
    average(x, cna_eff * c.sinc_aoa / c.ref_area, lx, lw)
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
        let (x, w) = body_cp(&nose(), &at(0.3, 0.0), &ModelSet::default(), BODY_LIFT_K);
        assert_eq!(x, 0.07);
        assert_eq!(w, 2.0 * PI * pow2(0.025) / (PI * pow2(0.025)));
    }

    #[test]
    fn body_lift_moves_the_cp_aft_with_angle() {
        let (x, _) = body_cp(&nose(), &at(0.3, 0.2), &ModelSet::default(), BODY_LIFT_K);
        assert!(x > 0.07 && x < 0.09);
        let tube = BodyAero {
            is_tube: 1,
            ..nose()
        };
        assert_eq!(
            body_cp(&tube, &at(0.3, 0.0), &ModelSet::default(), BODY_LIFT_K),
            (0.09, 0.0)
        );
    }

    #[test]
    fn supersonic_aero_grows_a_nose_above_mach_one() {
        let classic = body_cp(&nose(), &at(3.0, 0.0), &ModelSet::default(), BODY_LIFT_K).1;
        let grown = body_cp(
            &nose(),
            &at(3.0, 0.0),
            &ModelSet::of(&[MODEL_SUPERSONIC_AERO]),
            BODY_LIFT_K,
        )
        .1;
        assert_eq!(
            grown,
            nose().cna * (1.0 + 0.07 * (3.0 - 1.0)) / (PI * pow2(0.025))
        );
        assert!(grown > classic);
    }

    #[test]
    fn the_crossflow_table_is_continuous_across_its_pieces() {
        for (rec, edges) in [
            (1e6, &[0.1, 0.25, 0.4, 0.5, 0.6, 0.8, 1.6][..]),
            (1e4, &[0.2, 0.6, 0.8, 1.6][..]),
        ] {
            for &e in edges {
                let (lo, hi) = (crossflow_cd(e - 1e-9, rec), crossflow_cd(e + 1e-9, rec));
                // RASAero's pieces meet to within 0.005 (1.5 against the cubic's 1.4954 at 0.8).
                assert!((lo - hi).abs() < 5e-3, "Cdc steps at M_c {e}: {lo} to {hi}");
            }
        }
    }

    #[test]
    fn crossflow_replaces_galejs_only_when_selected() {
        use crate::layout::MODEL_RASAERO_CROSSFLOW;
        let c = at(0.6, 4f64.to_radians());
        assert_eq!(
            body_lift_k(&c, &ModelSet::default(), 1.0, 1.5e-5),
            BODY_LIFT_K
        );
        // L/D 20, M_c = 0.6 sin 4 deg, under 0.1: Cdc 1.2.
        let k = body_lift_k(&c, &ModelSet::of(&[MODEL_RASAERO_CROSSFLOW]), 1.0, 1.5e-5);
        assert_eq!(k, (0.509 + 0.183 * libm::log10(20.0)) * 1.2);
    }
}
