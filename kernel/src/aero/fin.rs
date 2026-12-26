//! FinSetCalc's non-axial terms for one fin: CNa of the isolated fin (calculateFinCNa1), its CP along the MAC, fin-fin
//! and body-fin interference (the NACA 1307 model or the scalar fallback), and the opt-in Rogers Kbf and supersonic
//! variants; roll forcing and damping; and the fin's friction, pressure and base drag.
use super::Forces;
use super::conditions::Conditions;
use super::cp_pos::cp_pos;
use super::interp::{Linear, Poly};
use super::math::{EPSILON, average, clamp, jmax, jmin, mmin, mmin3, pow2, safe_sqrt};
use super::models::{ModelSet, Term};
use super::naca1307::{Interference, Naca1307, wing_incidence_factor};
use crate::layout::{
    AIRFOIL_BICONVEX, AIRFOIL_DOUBLEWEDGE, AIRFOIL_HEXAGONAL, AIRFOIL_HEXBLUNTBASE, AIRFOIL_NACA,
    AIRFOIL_NONE, CROSS_AIRFOIL, CROSS_ROUNDED, CROSS_SQUARE, FinAero,
};
use core::f64::consts::PI;
use std::sync::OnceLock;

/// FinSetCalc.STALL_ANGLE: 20 degrees.
pub fn stall_angle() -> f64 {
    20.0 * PI / 180.0
}

fn naca_linear_angle() -> f64 {
    10.0 * PI / 180.0
}

const CNA_SUBSONIC: f64 = 0.9;
const CNA_SUPERSONIC: f64 = 1.5;
const GAMMA: f64 = 1.4;

fn cna_supersonic_b() -> f64 {
    libm::pow(pow2(CNA_SUPERSONIC) - 1.0, 1.5)
}

struct Tables {
    k1: Linear,
    k2: Linear,
    k3: Linear,
    cna: Poly,
}

/// FinSetCalc's static initializer: K1, K2 and K3 sampled from Mach 1.5 to 4.9, and the transonic bridge.
fn tables() -> &'static Tables {
    static TABLES: OnceLock<Tables> = OnceLock::new();
    TABLES.get_or_init(|| {
        let n = ((5.0 - CNA_SUPERSONIC) * 10.0) as usize;
        let (mut x, mut k1, mut k2, mut k3) =
            (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        for i in 0..n {
            let m = CNA_SUPERSONIC + i as f64 * 0.1;
            x[i] = m;
            k1[i] = k1_analytic(m);
            k2[i] = k2_analytic(m);
            k3[i] = k3_analytic(m);
        }
        Tables {
            k1: Linear::new(&x, &k1),
            k2: Linear::new(&x, &k2),
            k3: Linear::new(&x, &k3),
            cna: Poly::new(&[
                &[CNA_SUBSONIC, CNA_SUPERSONIC],
                &[CNA_SUBSONIC, CNA_SUPERSONIC],
                &[CNA_SUBSONIC],
            ]),
        }
    })
}

fn k1_analytic(m: f64) -> f64 {
    2.0 / safe_sqrt(m * m - 1.0)
}

fn k2_analytic(m: f64) -> f64 {
    let beta = safe_sqrt(m * m - 1.0);
    ((GAMMA + 1.0) * libm::pow(m, 4.0) - 4.0 * pow2(beta)) / (4.0 * libm::pow(beta, 4.0))
}

fn k3_analytic(m: f64) -> f64 {
    let beta = safe_sqrt(m * m - 1.0);
    ((GAMMA + 1.0) * libm::pow(m, 8.0)
        + (2.0 * pow2(GAMMA) - 7.0 * GAMMA - 5.0) * libm::pow(m, 6.0)
        + 10.0 * (GAMMA + 1.0) * libm::pow(m, 4.0)
        + 8.0)
        / (6.0 * libm::pow(beta, 7.0))
}

/// ssaeroScale: the Busemann level scaled to 2D linear theory with the tip correction, floored.
fn ssaero_scale(mach: f64, aspect_ratio: f64) -> f64 {
    let beta = safe_sqrt(mach * mach - 1.0);
    let corr = jmax(1.0 - 1.0 / (2.0 * aspect_ratio * beta), 0.25);
    2.0 * corr
}

/// calculateFinCNa1: one fin, no interference.
pub fn fin_cna1(f: &FinAero, c: &Conditions, m: &ModelSet) -> f64 {
    let supersonic = m.replaces(Term::FinNormalForceSupersonic);
    let mach = c.mach;
    let reference = c.ref_area;
    let alpha = mmin3(c.aoa, PI - c.aoa, stall_angle());
    if f.fin_area < EPSILON || f.span < EPSILON || f.cos_gamma < EPSILON {
        return 0.0;
    }
    if mach <= CNA_SUBSONIC {
        return 2.0 * PI * pow2(f.span)
            / (1.0
                + safe_sqrt(
                    1.0 + (1.0 - pow2(mach)) * pow2(pow2(f.span) / (f.fin_area * f.cos_gamma)),
                ))
            / reference;
    }
    if supersonic {
        let m_top = ss_bridge_top_mach(f.aspect_ratio);
        if mach >= m_top {
            return f.fin_area
                * ssaero_scale(mach, f.aspect_ratio)
                * (k1_analytic(mach)
                    + k2_analytic(mach) * alpha
                    + k3_analytic(mach) * pow2(alpha))
                / reference;
        }
        let sq = safe_sqrt(
            1.0 + (1.0 - pow2(CNA_SUBSONIC)) * pow2(f.span * f.span / (f.fin_area * f.cos_gamma)),
        );
        let sub_v = 2.0 * PI * pow2(f.span) / reference / (1.0 + sq);
        let sub_d = 2.0 * CNA_SUBSONIC * PI * libm::pow(f.span, 6.0)
            / (pow2(f.fin_area * f.cos_gamma) * reference * sq * pow2(1.0 + sq));
        let super_v = f.fin_area
            * ssaero_scale(m_top, f.aspect_ratio)
            * (k1_analytic(m_top) + k2_analytic(m_top) * alpha + k3_analytic(m_top) * pow2(alpha))
            / reference;
        let super_d =
            f.fin_area * ss_supersonic_cna_slope(m_top, alpha, f.aspect_ratio) / reference;
        return ss_bridge_interpolate(m_top, mach, &[sub_v, super_v, sub_d, super_d, 0.0]);
    }
    let t = tables();
    if mach >= CNA_SUPERSONIC {
        return f.fin_area
            * (t.k1.value(mach) + t.k2.value(mach) * alpha + t.k3.value(mach) * pow2(alpha))
            / reference;
    }
    let sq = safe_sqrt(
        1.0 + (1.0 - pow2(CNA_SUBSONIC)) * pow2(f.span * f.span / (f.fin_area * f.cos_gamma)),
    );
    let sub_v = 2.0 * PI * pow2(f.span) / reference / (1.0 + sq);
    let sub_d = 2.0 * CNA_SUBSONIC * PI * libm::pow(f.span, 6.0)
        / (pow2(f.fin_area * f.cos_gamma) * reference * sq * pow2(1.0 + sq));
    let super_v = f.fin_area
        * (t.k1.value(CNA_SUPERSONIC)
            + t.k2.value(CNA_SUPERSONIC) * alpha
            + t.k3.value(CNA_SUPERSONIC) * pow2(alpha))
        / reference;
    let super_d = -f.fin_area / reference * 2.0 * CNA_SUPERSONIC / cna_supersonic_b();
    t.cna
        .interpolate(mach, &[sub_v, super_v, sub_d, super_d, 0.0])
}

/// ssBridgeTopMach: where the analytic supersonic fin branch is trusted, so the top of the quartic bridge from
/// M0.9. The tip-corrected linear result is exact for a rectangular wing once A*beta >= 1, from M = sqrt(1 + 1/A^2);
/// floored at M1.2, where the Busemann alpha terms stay bounded, and capped at M1.5.
fn ss_bridge_top_mach(aspect_ratio: f64) -> f64 {
    if !(aspect_ratio > 0.0) {
        return CNA_SUPERSONIC;
    }
    clamp(
        libm::sqrt(1.0 + 1.0 / pow2(aspect_ratio)),
        SS_BRIDGE_MIN_MACH,
        CNA_SUPERSONIC,
    )
}

const SS_BRIDGE_MIN_MACH: f64 = 1.2;

/// ssBridge: the quartic on [0.9, m_top] (value and slope at both ends, zero curvature at 0.9), evaluated at mach.
/// The inverted system depends only on m_top, so the last one is kept.
fn ss_bridge_interpolate(m_top: f64, mach: f64, values: &[f64]) -> f64 {
    thread_local! {
        static BRIDGE: core::cell::RefCell<Option<(u64, Poly)>> = const { core::cell::RefCell::new(None) };
    }
    BRIDGE.with(|cell| {
        let mut slot = cell.borrow_mut();
        let key = m_top.to_bits();
        if !matches!(slot.as_ref(), Some((k, _)) if *k == key) {
            *slot = Some((
                key,
                Poly::new(&[
                    &[CNA_SUBSONIC, m_top],
                    &[CNA_SUBSONIC, m_top],
                    &[CNA_SUBSONIC],
                ]),
            ));
        }
        slot.as_ref()
            .map_or(0.0, |(_, p)| p.interpolate(mach, values))
    })
}

/// ssSupersonicCNaSlope: d/dM of ssaero_scale * (K1 + K2 a + K3 a^2) per unit fin area, analytic.
fn ss_supersonic_cna_slope(mach: f64, alpha: f64, aspect_ratio: f64) -> f64 {
    let b2 = mach * mach - 1.0;
    let beta = safe_sqrt(b2);
    let corr = 1.0 - 1.0 / (2.0 * aspect_ratio * beta);
    let scale = 2.0 * jmax(corr, 0.25);
    let d_scale = if corr > 0.25 {
        mach / (aspect_ratio * beta * b2)
    } else {
        0.0
    };
    let k = k1_analytic(mach) + k2_analytic(mach) * alpha + k3_analytic(mach) * pow2(alpha);
    let dk1 = -2.0 * mach / (beta * b2);
    let dk2 = -(GAMMA + 1.0) * libm::pow(mach, 3.0) / (b2 * b2 * b2) + 2.0 * mach / (b2 * b2);
    let p = (GAMMA + 1.0) * libm::pow(mach, 8.0)
        + (2.0 * pow2(GAMMA) - 7.0 * GAMMA - 5.0) * libm::pow(mach, 6.0)
        + 10.0 * (GAMMA + 1.0) * libm::pow(mach, 4.0)
        + 8.0;
    let dp = 8.0 * (GAMMA + 1.0) * libm::pow(mach, 7.0)
        + 6.0 * (2.0 * pow2(GAMMA) - 7.0 * GAMMA - 5.0) * libm::pow(mach, 5.0)
        + 40.0 * (GAMMA + 1.0) * libm::pow(mach, 3.0);
    let beta7 = libm::pow(beta, 7.0);
    let dk3 = dp / (6.0 * beta7) - 7.0 * mach * p / (6.0 * beta7 * b2);
    d_scale * k + scale * (dk1 + dk2 * alpha + dk3 * pow2(alpha))
}

/// calculateBodyFinInterferenceFactor: (1 + tau)^2 subsonic, 1 + tau supersonic, blended between.
pub fn body_fin_interference_factor(tau: f64, mach: f64) -> f64 {
    let fin_in_body = 1.0 + tau;
    if mach <= CNA_SUBSONIC {
        return pow2(fin_in_body);
    }
    if mach >= CNA_SUPERSONIC {
        return fin_in_body;
    }
    let body_in_fin = tau * fin_in_body;
    let weight = (CNA_SUPERSONIC - mach) / (CNA_SUPERSONIC - CNA_SUBSONIC);
    fin_in_body + weight * body_in_fin
}

/// calculateNacaApplicabilityWeight: 1 to 10 degrees, smoothly to 0 at the stall angle.
pub fn naca_applicability_weight(aoa: f64) -> f64 {
    let stall = stall_angle();
    if !aoa.is_finite() || aoa < 0.0 || aoa >= stall {
        return 0.0;
    }
    let linear = naca_linear_angle();
    if aoa <= linear {
        return 1.0;
    }
    let fraction = (aoa - linear) / (stall - linear);
    let smooth = fraction * fraction * (3.0 - 2.0 * fraction);
    1.0 - smooth
}

/// kWB1307: the exact slender-body K_W(B) for lambda = r / (s + r).
pub fn k_wb_1307(lam: f64) -> f64 {
    if lam <= EPSILON {
        return 1.0;
    }
    if lam >= 1.0 - 1e-9 {
        return 2.0;
    }
    let num = (1.0 + libm::pow(lam, 4.0)) * (0.5 * libm::atan(0.5 * (1.0 / lam - lam)) + PI / 4.0)
        - pow2(lam) * ((1.0 / lam - lam) + 2.0 * libm::atan(lam));
    (2.0 / PI) * num / pow2(1.0 - lam)
}

/// How a fin set's body interference scales one fin's CNa: the NACA 1307 factors (KWB and KBW) when the Rogers Kbf
/// model replaces it, else the scalar fallback, blended with the NACA 1307 model by its applicability weight.
#[derive(Clone, Copy, Debug)]
enum BodyInterference {
    Kbf(f64),
    /// The fallback's factor, and the NACA 1307 weight and factors where the weight is positive.
    Fallback {
        factor: f64,
        naca: Option<(f64, Interference)>,
    },
}

/// What calculateNonaxialForces computes alike for every fin of a set at one set of conditions: everything but the
/// fin's roll angle. A set's fins share their FinAero, so each of these is computed once per set (fin_set_terms) and
/// each fin's forces from them (fin_forces_from), with the same operations in the same order as one fin at a time.
#[derive(Clone, Copy, Debug)]
pub struct FinSetTerms {
    cna1: f64,
    tau: f64,
    fin_cp: f64,
    interference: BodyInterference,
    roll_force: f64,
    roll_damp: f64,
}

/// A fin set's shared terms at the conditions given; None for a degenerate fin, which has no force.
pub fn fin_set_terms(
    f: &FinAero,
    chords: &[f64],
    c: &Conditions,
    m: &ModelSet,
) -> Option<FinSetTerms> {
    if f.fin_area < EPSILON || f.mac_span < EPSILON {
        return None;
    }
    let cna1 = fin_cna1(f, c, m);
    let r = f.body_radius;
    let mut tau = r / (f.span + r);
    if tau.is_nan() || tau.is_infinite() {
        tau = 0.0;
    }
    let fin_cp = f.mac_lead + cp_pos(c.mach, c.beta, f.aspect_ratio) * f.mac_length;
    let roll_interference = wing_incidence_factor(tau, c.mach, f.aspect_ratio, f.rectangular != 0);
    let interference = if m.replaces(Term::FinBodyInterference) {
        let kwb = k_wb_1307(tau);
        let kbw = pow2(1.0 + tau) - kwb;
        BodyInterference::Kbf(kwb + f.afterbody_factor * kbw)
    } else {
        let weight = if f.has_naca == 0 {
            0.0
        } else {
            naca_applicability_weight(c.aoa)
        };
        let naca = if weight > 0.0 {
            let slope = cna1 * c.ref_area / f.fin_area;
            Some((weight, naca(f).calculate(c.mach, slope)))
        } else {
            None
        };
        BodyInterference::Fallback {
            factor: body_fin_interference_factor(tau, c.mach),
            naca,
        }
    };
    let mut roll_force = (f.mac_span + r) * cna1 * roll_interference * f.cant_angle / c.ref_length;
    let stall = stall_angle();
    if c.aoa > stall {
        roll_force *= clamp(1.0 - (c.aoa - stall) / (stall / 2.0), 0.0, 1.0);
    }
    let roll_damp = damping_moment(f, chords, c);
    Some(FinSetTerms {
        cna1,
        tau,
        fin_cp,
        interference,
        roll_force,
        roll_damp,
    })
}

/// One fin's CP (x in the fin set's frame, weight CNa) and CN, as calculateNonaxialForces sets them. `x_rotation` is
/// the instance's roll angle.
#[cfg(test)]
pub fn fin_forces(
    f: &FinAero,
    chords: &[f64],
    c: &Conditions,
    x_rotation: f64,
    m: &ModelSet,
) -> Forces {
    match fin_set_terms(f, chords, c, m) {
        Some(t) => fin_forces_from(f, &t, c, x_rotation, m),
        None => Forces::default(),
    }
}

/// fin_forces from its set's shared terms.
pub fn fin_forces_from(
    f: &FinAero,
    t: &FinSetTerms,
    c: &Conditions,
    x_rotation: f64,
    m: &ModelSet,
) -> Forces {
    let FinSetTerms {
        cna1,
        tau,
        fin_cp,
        interference,
        roll_force,
        roll_damp,
    } = *t;
    let mut cna = cna1 * pow2(libm::sin(c.theta - x_rotation));
    match f.interference_fin_count {
        1..=4 => {}
        5 => cna *= 0.948,
        6 => cna *= 0.913,
        7 => cna *= 0.854,
        8 => cna *= 0.81,
        _ => cna *= 0.75,
    }
    let mut x = fin_cp;
    let mut naca_active = false;
    match interference {
        BodyInterference::Kbf(factor) => cna *= factor,
        BodyInterference::Fallback { factor, naca } => {
            let isolated = cna;
            let fallback = isolated * factor;
            if let Some((weight, interference)) = naca {
                let fin_cna = isolated * interference.fin_factor;
                let body_cna = isolated * interference.body_factor;
                let naca_cna = fin_cna + body_cna;
                let fallback_moment = fallback * fin_cp;
                let naca_moment = fin_cna * fin_cp + body_cna * interference.body_cp;
                cna = fallback + weight * (naca_cna - fallback);
                if cna > EPSILON {
                    x = (fallback_moment + weight * (naca_moment - fallback_moment)) / cna;
                }
                naca_active = true;
            } else {
                cna = fallback;
            }
        }
    }
    let (mut cp_x, mut cp_w) = (x, cna);
    if m.replaces(Term::FinBodyCarryover)
        && !m.replaces(Term::FinBodyInterference)
        && !naca_active
        && tau > 0.0
    {
        let mut x_carry = x;
        if f.root_lead.is_finite() && f.root_trail.is_finite() {
            x_carry = f.root_lead + 0.25 * (f.root_trail - f.root_lead);
        }
        (cp_x, cp_w) = average(cp_x, cp_w, x_carry, tau * cna);
    }
    let cn = cp_w * mmin(c.aoa, stall_angle());
    Forces {
        cp_x,
        cp_w,
        cn,
        roll_force,
        roll_damp,
    }
}

/// FinSetCalc.DIVISIONS.
pub const DIVISIONS: usize = 48;

/// calculateDampingMoment: roll damping at the conditions' roll rate, chord by chord when the tips stall.
fn damping_moment(f: &FinAero, chords: &[f64], c: &Conditions) -> f64 {
    let roll_rate = c.roll_rate;
    let velocity = c.velocity();
    if roll_rate.abs() < 0.1 || velocity < EPSILON {
        return 0.0;
    }
    let mach = c.mach;
    let abs_rate = roll_rate.abs();
    if abs_rate * (f.body_radius + f.span) / velocity > 15.0 * PI / 180.0 {
        let mut sum = 0.0;
        for (i, chord) in chords.iter().enumerate().take(DIVISIONS) {
            let dist = f.body_radius + f.span * i as f64 / DIVISIONS as f64;
            let aoa = jmin(abs_rate * dist / velocity, 15.0 * PI / 180.0);
            sum += chord * dist * aoa;
        }
        sum = sum * (f.span / DIVISIONS as f64) * 2.0 * PI / c.beta / (c.ref_area * c.ref_length);
        return sign(roll_rate) * sum;
    }
    if mach <= CNA_SUBSONIC {
        return 2.0 * PI * roll_rate * f.roll_sum / (c.ref_area * c.ref_length * velocity * c.beta);
    }
    if mach >= CNA_SUPERSONIC {
        let t = tables();
        let (k1, k2, k3) = (t.k1.value(mach), t.k2.value(mach), t.k3.value(mach));
        let mut sum = 0.0;
        for (i, chord) in chords.iter().enumerate().take(DIVISIONS) {
            let y = i as f64 * f.span / (DIVISIONS - 1) as f64;
            let angle = roll_rate * (f.body_radius + y) / velocity;
            sum += (k1 * angle + k2 * angle * angle + k3 * angle * angle * angle)
                * chord
                * (f.body_radius + y);
        }
        return sum * f.span / (DIVISIONS - 1) as f64 / (c.ref_area * c.ref_length);
    }
    let mut cond = *c;
    cond.set_mach(CNA_SUBSONIC - 0.01);
    let subsonic = damping_moment(f, chords, &cond);
    cond.set_mach(CNA_SUPERSONIC + 0.01);
    let supersonic = damping_moment(f, chords, &cond);
    subsonic * (CNA_SUPERSONIC - mach) / (CNA_SUPERSONIC - CNA_SUBSONIC)
        + supersonic * (mach - CNA_SUBSONIC) / (CNA_SUPERSONIC - CNA_SUBSONIC)
}

/// MathUtil.sign: -1 below zero, else 1.
fn sign(x: f64) -> f64 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

/// FinSetCalc.calculateFrictionCD; the Kbf and supersonic models add the fin interference drag.
pub fn friction_cd(f: &FinAero, component_cf: f64, ref_area: f64, m: &ModelSet) -> f64 {
    if f.fin_area < EPSILON || f.mac_length < EPSILON {
        return 0.0;
    }
    let mut cd =
        component_cf * (1.0 + 2.0 * f.thickness / f.mac_length) * 2.0 * f.fin_area / ref_area;
    if m.replaces(Term::FinInterferenceDrag) {
        cd *= 1.8;
    }
    cd
}

const WAVE_ONSET_MACH: f64 = 0.90;
const WAVE_PEAK_MACH: f64 = 1.05;
const SS_TRANSONIC_K: f64 = 1.0;

/// thicknessWaveSweepFactor: the two-edge sweep relief on thickness wave drag. Under the supersonic model (`wave_shape`)
/// or for the unnamed airfoil, beta is the thickness-corrected one at Mach 1.05 or above; a named section under Kbf
/// alone takes the free-stream beta with Mach floored at 1.2.
fn thickness_wave_sweep_factor(
    f: &FinAero,
    mach: f64,
    tau: f64,
    wave_shape: bool,
    faces: (f64, f64, f64),
) -> f64 {
    let beta = if wave_shape {
        beta_eff_thickness(jmax(mach, WAVE_PEAK_MACH), tau)
    } else {
        f64::sqrt(pow2(jmax(mach, 1.2)) - 1.0)
    };
    section_sweep_factor(f, beta, faces)
}

/// sectionSweepFactor: the forward and aft face families, each by its own edge's sweep, weighted by their shares.
fn section_sweep_factor(
    f: &FinAero,
    beta: f64,
    (forward_weight, forward_fraction, aft_fraction): (f64, f64, f64),
) -> f64 {
    if !(f.span > 0.0) || !f.span.is_finite() || !(beta > 0.0) || !beta.is_finite() {
        return 1.0;
    }
    let forward = sweep_family(f, beta, f.cos_gamma_lead, forward_fraction * f.mac_length);
    if forward_weight == 1.0 {
        return forward;
    }
    let aft = sweep_family(f, beta, f.cos_gamma_trail, aft_fraction * f.mac_length);
    if forward == 1.0 && aft == 1.0 {
        return 1.0;
    }
    forward_weight * forward + (1.0 - forward_weight) * aft
}

/// sweepFamily: no relief behind a supersonic edge; behind a subsonic one, chi (p + (1-p) chi⁴), chi = beta / tan.
fn sweep_family(f: &FinAero, beta: f64, cosine: f64, face_length: f64) -> f64 {
    if cosine >= 1.0 {
        return 1.0;
    }
    if !(cosine >= f64::MIN_POSITIVE) {
        return 0.0; // The limit of infinite sweep at finite beta.
    }
    let tangent = f64::sqrt(1.0 - pow2(cosine)) / cosine;
    if tangent <= beta {
        return 1.0;
    }
    let chi = beta / tangent;
    let p = slender_sweep_slope(face_length / f.span / tangent);
    jmin(1.0, chi * (p + (1.0 - p) * pow2(pow2(chi))))
}

/// slenderSweepSlope: Ward's slender-body slope of a face, symmetric in lambda and 1/lambda.
fn slender_sweep_slope(lambda: f64) -> f64 {
    if !(lambda > 1e-9) || !lambda.is_finite() {
        return 0.0;
    }
    let x = if lambda > 1.0 { 1.0 / lambda } else { lambda };
    let delta = 1.0 - x;
    let middle = if delta > 1e-12 {
        pow2(delta) * libm::log1p(-x)
    } else {
        0.0
    };
    (pow2(1.0 + x) * libm::log1p(x) + middle - 2.0 * pow2(x) * libm::log(x)) / (PI * x)
}

fn beta_eff_thickness(mach: f64, tau: f64) -> f64 {
    let beta = safe_sqrt(mach * mach - 1.0);
    let beta_t =
        f64::sqrt(SS_TRANSONIC_K) * libm::pow((GAMMA + 1.0) * mach * mach * tau, 1.0 / 3.0);
    jmax(beta, beta_t)
}

/// thicknessWave: zero to Mach 0.9, a smoothstep rise to the peak at 1.05, then factor tau²/beta.
fn thickness_wave(mach: f64, factor: f64, tau: f64) -> f64 {
    if mach <= WAVE_ONSET_MACH || tau <= 0.0 {
        return 0.0;
    }
    let peak = factor * tau * tau / beta_eff_thickness(WAVE_PEAK_MACH, tau);
    if mach >= WAVE_PEAK_MACH {
        return factor * tau * tau / beta_eff_thickness(mach, tau);
    }
    let t = (mach - WAVE_ONSET_MACH) / (WAVE_PEAK_MACH - WAVE_ONSET_MACH);
    peak * t * t * (3.0 - 2.0 * t)
}

/// The rounded leading-edge pressure fit FinSetCalc uses for round edges and blunt airfoil noses.
fn round_edge_cd(mach: f64) -> f64 {
    if mach < 0.9 {
        libm::pow(1.0 - pow2(mach), -0.417) - 1.0
    } else if mach < 1.0 {
        1.0 - 1.785 * (mach - 0.9)
    } else {
        1.214 - 0.502 / pow2(mach) + 0.1095 / pow2(pow2(mach))
    }
}

/// FinSetCalc.calculatePressureCD.
pub fn pressure_cd(f: &FinAero, c: &Conditions, stagnation: f64, base: f64, m: &ModelSet) -> f64 {
    if f.fin_area < EPSILON {
        return 0.0;
    }
    let mach = c.mach;
    if f.airfoil != AIRFOIL_NONE && m.replaces(Term::FinSectionPressure) {
        return section_pressure_cd(f, c, base, m.replaces(Term::FinThicknessWave));
    }
    if m.replaces(Term::FinSharpAirfoilWave) && f.cross_section == CROSS_AIRFOIL {
        let tc = if f.mac_length > EPSILON {
            f.thickness / f.mac_length
        } else {
            0.0
        };
        let wave = thickness_wave(mach, 16.0 / 3.0, tc);
        return wave * thickness_wave_sweep_factor(f, mach, tc, true, (0.5, 0.5, 0.5)) * f.fin_area
            / c.ref_area;
    }
    let mut cd = if f.cross_section == CROSS_AIRFOIL || f.cross_section == CROSS_ROUNDED {
        round_edge_cd(mach)
    } else {
        stagnation
    };
    cd *= pow2(f.cos_gamma_lead);
    cd *= f.span * f.thickness / c.ref_area;
    cd
}

/// FinSetCalc.calculateComponentBaseCD: the trailing edge, square full and rounded half. An airfoil section's base is in
/// `section_pressure_cd`.
pub fn base_cd(f: &FinAero, base: f64, ref_area: f64, m: &ModelSet) -> f64 {
    if f.fin_area < EPSILON || (f.airfoil != AIRFOIL_NONE && m.replaces(Term::FinSectionPressure)) {
        return 0.0;
    }
    let mut cd = 0.0;
    if f.cross_section == CROSS_SQUARE {
        cd = base;
    } else if f.cross_section == CROSS_ROUNDED {
        cd = base / 2.0;
    }
    cd *= f.span * f.thickness / ref_area;
    cd
}

/// sectionPressureCD: linearized thickness wave drag per airfoil section, blunt base and leading-edge radius.
fn section_pressure_cd(f: &FinAero, c: &Conditions, base_cd: f64, wave_shape: bool) -> f64 {
    let mach = c.mach;
    let tau = if f.mac_length > EPSILON {
        f.thickness / f.mac_length
    } else {
        0.0
    };
    let a1 = if f.airfoil_le_diamond > 0.0 && f.mac_length > EPSILON {
        clamp(f.airfoil_le_diamond / f.mac_length, 0.05, 0.95)
    } else {
        f64::NAN
    };
    let a2 = if f.airfoil_te_diamond > 0.0 && f.mac_length > EPSILON {
        clamp(f.airfoil_te_diamond / f.mac_length, 0.05, 0.95)
    } else {
        f64::NAN
    };
    let mut base_frac = 0.0;
    let mut le_r = f.fin_le_radius;
    // The sweep law's forward weight and the forward and aft face fractions of the chord.
    let mut faces = (0.5, 0.5, 0.5);
    let thickness_factor = match f.airfoil {
        AIRFOIL_HEXAGONAL => {
            let f1 = if a1.is_nan() { 1.0 / 3.0 } else { a1 };
            let f2 = if a2.is_nan() { 1.0 / 3.0 } else { a2 };
            faces = (f2 / (f1 + f2), f1, f2);
            1.0 / f1 + 1.0 / f2
        }
        AIRFOIL_NACA => {
            le_r = 1.1019 * tau * tau * f.mac_length;
            16.0 / 3.0
        }
        AIRFOIL_DOUBLEWEDGE => {
            let m = if a1.is_nan() {
                0.5
            } else {
                clamp(a1, 0.1, 0.9)
            };
            faces = (1.0 - m, m, 1.0 - m);
            1.0 / (m * (1.0 - m))
        }
        AIRFOIL_BICONVEX => 16.0 / 3.0,
        AIRFOIL_HEXBLUNTBASE => {
            let f1 = if a1.is_nan() { 1.0 / 3.0 } else { a1 };
            base_frac = 1.0;
            faces = (1.0, f1, 0.0);
            1.0 / f1
        }
        _ => {
            base_frac = 1.0;
            faces = (1.0, 1.0, 0.0);
            1.0
        }
    };
    let mut wave = 0.0;
    if wave_shape {
        wave = thickness_wave(mach, thickness_factor, tau);
    } else if mach > 0.9 && tau > 0.0 {
        let beta12 = safe_sqrt(1.2 * 1.2 - 1.0);
        let wave12 = thickness_factor * tau * tau / beta12;
        if mach >= 1.2 {
            let beta = safe_sqrt(mach * mach - 1.0);
            wave = thickness_factor * tau * tau / beta;
        } else {
            wave = wave12 * (mach - 0.9) / 0.3;
        }
    }
    wave *= thickness_wave_sweep_factor(f, mach, tau, wave_shape, faces);
    let base = base_frac * base_cd * tau;
    let mut le = 0.0;
    if le_r > 0.0 && f.mac_length > EPSILON {
        le = round_edge_cd(mach) * pow2(f.cos_gamma_lead) * (2.0 * le_r / f.mac_length);
    }
    (wave + base + le) * f.fin_area / c.ref_area
}

fn naca(f: &FinAero) -> Naca1307 {
    Naca1307 {
        body_radius: f.body_radius,
        exposed_span: f.span,
        root_chord: f.naca_root_chord,
        tip_chord: f.naca_tip_chord,
        leading_edge_sweep: f.naca_sweep,
        aspect_ratio: f.aspect_ratio,
        body_end: f.naca_body_end,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{MODEL_ROGERS_KBF, MODEL_SUPERSONIC_AERO};

    /// A trapezoid with a 5 cm root, 3 cm tip, 3 cm span and 2 cm sweep on a 2.5 cm radius body.
    fn fin() -> FinAero {
        FinAero {
            interference_fin_count: 3,
            has_naca: 0,
            fin_area: 0.0012,
            span: 0.03,
            mac_span: 0.014,
            mac_lead: 0.009,
            mac_length: 0.041,
            cos_gamma: 0.83,
            aspect_ratio: 1.5,
            body_radius: 0.025,
            afterbody_factor: 1.0,
            root_lead: 0.0,
            root_trail: 0.05,
            naca_root_chord: 0.05,
            naca_tip_chord: 0.03,
            naca_sweep: 0.02,
            naca_body_end: 0.05,
            ..FinAero::default()
        }
    }

    const CHORDS: [f64; DIVISIONS] = [0.04; DIVISIONS];

    fn at(mach: f64, aoa: f64) -> Conditions {
        let mut c = Conditions::new(0.05, PI * pow2(0.025));
        c.set_mach(mach);
        c.set_aoa(aoa);
        c
    }

    #[test]
    fn cna1_is_continuous_across_the_transonic_bridge() {
        let f = fin();
        let below = fin_cna1(&f, &at(0.9, 0.0), &ModelSet::default());
        let above = fin_cna1(&f, &at(0.9 + 1e-9, 0.0), &ModelSet::default());
        assert!((below - above).abs() < 1e-6 * below);
        let low = fin_cna1(&f, &at(1.5 - 1e-9, 0.0), &ModelSet::default());
        let high = fin_cna1(&f, &at(1.5, 0.0), &ModelSet::default());
        assert!((low - high).abs() < 1e-6 * high);
    }

    #[test]
    fn supersonic_aero_scales_the_busemann_level() {
        let f = fin();
        let classic = fin_cna1(&f, &at(2.0, 0.0), &ModelSet::default());
        let scaled = fin_cna1(&f, &at(2.0, 0.0), &ModelSet::of(&[MODEL_SUPERSONIC_AERO]));
        assert!(scaled > classic);
    }

    #[test]
    fn a_fin_at_ninety_degrees_carries_the_full_slope() {
        let f = fin();
        let c = at(0.3, 0.0);
        let Forces {
            cp_x: x,
            cp_w: w,
            cn,
            ..
        } = fin_forces(&f, &CHORDS, &c, PI / 2.0, &ModelSet::default());
        let tau = f.body_radius / (f.span + f.body_radius);
        let want =
            fin_cna1(&f, &c, &ModelSet::default()) * pow2(libm::sin(-PI / 2.0)) * pow2(1.0 + tau);
        assert_eq!(w.to_bits(), want.to_bits());
        assert_eq!(x, f.mac_lead + 0.25 * f.mac_length);
        assert_eq!(cn, 0.0);
    }

    #[test]
    fn rogers_kbf_moves_the_cp_toward_the_root_quarter_chord() {
        let f = fin();
        let c = at(0.3, 0.0);
        let Forces {
            cp_x: x0, cp_w: w0, ..
        } = fin_forces(&f, &CHORDS, &c, PI / 2.0, &ModelSet::default());
        let Forces {
            cp_x: x1, cp_w: w1, ..
        } = fin_forces(
            &f,
            &CHORDS,
            &c,
            PI / 2.0,
            &ModelSet::of(&[MODEL_ROGERS_KBF]),
        );
        assert!(w1 > w0);
        assert!(x1 < x0 && x1 > 0.0125);
    }

    #[test]
    fn the_naca_model_replaces_the_fallback_when_present() {
        let f = FinAero {
            has_naca: 1,
            ..fin()
        };
        let c = at(0.3, 0.0);
        let Forces { cp_w: w, .. } = fin_forces(
            &f,
            &CHORDS,
            &c,
            PI / 2.0,
            &ModelSet::of(&[MODEL_ROGERS_KBF]),
        );
        let Forces {
            cp_x: _,
            cp_w: w_plain,
            ..
        } = fin_forces(&f, &CHORDS, &c, PI / 2.0, &ModelSet::default());
        // Kbf is suppressed while the NACA model is active.
        assert_eq!(w.to_bits(), w_plain.to_bits());
        assert_eq!(naca_applicability_weight(0.0), 1.0);
        assert_eq!(naca_applicability_weight(stall_angle()), 0.0);
    }

    #[test]
    fn many_fins_lose_efficiency_and_a_degenerate_fin_has_no_force() {
        let c = at(0.3, 0.0);
        let with = |f: FinAero, roll: f64| fin_forces(&f, &CHORDS, &c, roll, &ModelSet::default());
        let w4 = with(
            FinAero {
                interference_fin_count: 4,
                ..fin()
            },
            PI / 2.0,
        )
        .cp_w;
        let w9 = with(
            FinAero {
                interference_fin_count: 9,
                ..fin()
            },
            PI / 2.0,
        )
        .cp_w;
        assert!((w9 - w4 * 0.75).abs() < 1e-15 * w4);
        let flat = FinAero {
            fin_area: 0.0,
            ..fin()
        };
        assert_eq!(with(flat, 0.0), Forces::default());
        assert_eq!(k_wb_1307(0.0), 1.0);
        assert!(k_wb_1307(0.4) > 1.0 && k_wb_1307(0.4) < 2.0);
    }
}
