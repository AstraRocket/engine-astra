//! SymmetricComponentCalc's drag: skin friction, and the pressure drag of a nose (its Mach table built once per
//! part), a shoulder or a boattail, with the opt-in supersonic and stubby-nose replacements.
use super::drag::stagnation_cd;
use super::interp::{Linear, Poly, eval};
use super::math::{clamp, equals, jmin, pow2, safe_sqrt};
use super::models::{ModelSet, Term};
use super::{drag, rasaero};
use crate::layout::{
    BodyAero, NOSE_NONE, SHAPE_CONICAL, SHAPE_ELLIPSOID, SHAPE_HAACK, SHAPE_OGIVE, SHAPE_PARABOLIC,
    SHAPE_POWER,
};
use core::f64::consts::PI;
use std::sync::OnceLock;

/// AtmosphericConditions.GAMMA.
const GAMMA: f64 = 1.4;

const BT_ONSET_MACH: f64 = 0.90;
const BT_PLATEAU_MACH: f64 = 1.05;
const BT_TRUST_MACH: f64 = 1.20;
const CAL_BRIDGE_SLOPE_CAP: f64 = 2.0;
const STUBBY_NOSE_FINENESS_LIMIT: f64 = 1.8;
const STUBBY_NOSE_ROUNDNESS: f64 = 1.0 / 3.0;

/// SymmetricComponentCalc.calculateFrictionCD.
pub fn friction_cd(b: &BodyAero, component_cf: f64, ref_area: f64) -> f64 {
    component_cf * b.wet_area / ref_area
}

/// The once-per-part nose table (calculateNoseInterpolator) and what it decided about the supersonic branches.
#[derive(Clone)]
pub struct NoseTable {
    interpolator: Linear,
    analytic_nose: bool,
    analytic_mul: f64,
    fleeman_nose: bool,
    fleeman_n: f64,
}

struct Tables {
    ellipsoid: Linear,
    x14: Linear,
    x12: Linear,
    x34: Linear,
    von_karman: Linear,
    lv_haack: Linear,
    parabolic: Linear,
    parabolic12: Linear,
    parabolic34: Linear,
    blunt: Linear,
    conical_poly: Poly,
}

/// SymmetricComponentCalc's static tables: NASA TR-R-100 nose drag at fineness 3, and the blunt body.
fn tables() -> &'static Tables {
    static TABLES: OnceLock<Tables> = OnceLock::new();
    TABLES.get_or_init(|| {
        let mut blunt = Linear::default();
        let mut m = 0.0;
        while m < 3.0 {
            blunt.add_point(m, stagnation_cd(m));
            m += 0.05;
        }
        Tables {
            ellipsoid: Linear::new(
                &[1.2, 1.25, 1.3, 1.4, 1.6, 2.0, 2.4],
                &[0.110, 0.128, 0.140, 0.148, 0.152, 0.159, 0.162],
            ),
            x14: Linear::new(
                &[1.2, 1.3, 1.4, 1.6, 1.8, 2.2, 2.6, 3.0, 3.6],
                &[
                    0.140, 0.156, 0.169, 0.192, 0.206, 0.227, 0.241, 0.249, 0.252,
                ],
            ),
            x12: Linear::new(
                &[0.925, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3, 1.7, 2.0],
                &[0.0, 0.014, 0.050, 0.060, 0.059, 0.081, 0.084, 0.085, 0.078],
            ),
            x34: Linear::new(
                &[0.8, 0.9, 1.0, 1.06, 1.2, 1.4, 1.6, 2.0, 2.8, 3.4],
                &[
                    0.0, 0.015, 0.078, 0.121, 0.110, 0.098, 0.090, 0.084, 0.078, 0.074,
                ],
            ),
            von_karman: Linear::new(
                &[0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0, 3.0],
                &[
                    0.0, 0.010, 0.027, 0.055, 0.070, 0.081, 0.095, 0.097, 0.091, 0.083,
                ],
            ),
            lv_haack: Linear::new(
                &[0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0],
                &[0.0, 0.010, 0.024, 0.066, 0.084, 0.100, 0.114, 0.117, 0.113],
            ),
            parabolic: Linear::new(
                &[0.95, 0.975, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7],
                &[0.0, 0.016, 0.041, 0.092, 0.109, 0.119, 0.113, 0.108],
            ),
            parabolic12: Linear::new(
                &[0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.3, 1.5, 1.8],
                &[0.0, 0.016, 0.042, 0.100, 0.126, 0.125, 0.100, 0.090, 0.088],
            ),
            parabolic34: Linear::new(
                &[0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7],
                &[0.0, 0.023, 0.073, 0.098, 0.107, 0.106, 0.089, 0.082],
            ),
            blunt,
            conical_poly: Poly::new(&[&[1.0, 1.3], &[1.0, 1.3]]),
        }
    })
}

/// calculateOgiveNoseInterpolator: a cone of the given slope, the M1 to 1.3 bridge then the direct formula.
/// waveSinphi: the slope the wave drag is built from, upstream's sinphi unless the joint slope replaces it.
fn wave_sinphi(b: &BodyAero, m: &ModelSet) -> f64 {
    if m.replaces(Term::OgiveJointSlope) {
        b.joint_sinphi
    } else {
        b.sinphi
    }
}

fn ogive_nose_interpolator(param: f64, sinphi: f64) -> Linear {
    let t = tables();
    let mut interpolator = Linear::default();
    let cd_mach1 = sinphi;
    let cd_mach1_3 = 2.1 * pow2(sinphi) + 0.6019 * sinphi;
    let poly = t.conical_poly.interpolator(&[
        cd_mach1,
        cd_mach1_3,
        4.0 / (GAMMA + 1.0) * (1.0 - 0.5 * cd_mach1),
        -1.1341 * sinphi,
    ]);
    let mul = 0.72 * pow2(param - 0.5) + 0.82;
    let mut m = 1.0;
    while m < 1.3001 {
        interpolator.add_point(m, mul * eval(m, &poly));
        m += 0.02;
    }
    let mut m = 1.32;
    while m < 4.0 {
        interpolator.add_point(
            m,
            mul * (2.1 * pow2(sinphi) + 0.5 * sinphi / safe_sqrt(m * m - 1.0)),
        );
        m += 0.02;
    }
    interpolator
}

impl NoseTable {
    /// calculateNoseInterpolator, then the stubby-nose floor.
    pub fn build(b: &BodyAero, m: &ModelSet) -> NoseTable {
        let t = tables();
        let is_nose = b.nose_shape != NOSE_NONE;
        let param = b.shape_parameter;
        let mut table = NoseTable {
            interpolator: Linear::default(),
            analytic_nose: false,
            analytic_mul: 1.0,
            fleeman_nose: false,
            fleeman_n: 0.0,
        };
        let cone_slope = || 1.0 / safe_sqrt(1.0 + 4.0 * pow2(b.fineness));
        let joint = m.replaces(Term::OgiveJointSlope);
        let mut int1: Option<Linear> = None;
        let mut int2: Option<Linear> = None;
        let mut p = 0.0;
        match b.shape {
            SHAPE_CONICAL => {
                table.interpolator = ogive_nose_interpolator(0.0, b.sinphi);
                table.analytic_nose = true;
                table.analytic_mul = 0.72 * pow2(0.0 - 0.5) + 0.82;
            }
            SHAPE_OGIVE => {
                if m.replaces(Term::NoseOgiveWave) && is_nose && param >= 0.35 {
                    table.interpolator = table.fleeman_nose_interpolator(b);
                } else {
                    let slope = if joint { b.joint_sinphi } else { cone_slope() };
                    table.interpolator = ogive_nose_interpolator(param, slope);
                    table.analytic_nose = true;
                    table.analytic_mul = 0.72 * pow2(param - 0.5) + 0.82;
                }
            }
            SHAPE_ELLIPSOID => int1 = Some(t.ellipsoid.clone()),
            SHAPE_POWER => {
                if param <= 0.25 {
                    int1 = Some(t.blunt.clone());
                    int2 = Some(t.x14.clone());
                    p = param * 4.0;
                } else if param <= 0.5 {
                    int1 = Some(t.x14.clone());
                    int2 = Some(t.x12.clone());
                    p = (param - 0.25) * 4.0;
                } else if param <= 0.75 {
                    int1 = Some(t.x12.clone());
                    int2 = Some(t.x34.clone());
                    p = (param - 0.5) * 4.0;
                } else {
                    int1 = Some(t.x34.clone());
                    int2 = Some(ogive_nose_interpolator(0.0, cone_slope()));
                    p = (param - 0.75) * 4.0;
                }
            }
            SHAPE_PARABOLIC => {
                if param <= 0.5 {
                    int1 = Some(ogive_nose_interpolator(0.0, cone_slope()));
                    int2 = Some(t.parabolic12.clone());
                    p = param * 2.0;
                } else if param <= 0.75 {
                    int1 = Some(t.parabolic12.clone());
                    int2 = Some(t.parabolic34.clone());
                    p = (param - 0.5) * 4.0;
                } else {
                    int1 = Some(t.parabolic34.clone());
                    int2 = Some(t.parabolic.clone());
                    p = (param - 0.75) * 4.0;
                }
            }
            SHAPE_HAACK => {
                int1 = Some(t.von_karman.clone());
                int2 = Some(t.lv_haack.clone());
                p = param * 3.0;
            }
            _ => {}
        }
        // A parameterized shape blends its two bounding fineness-3 tables.
        if let (Some(i1), Some(i2)) = (&int1, &int2) {
            let mut int3 = Linear::default();
            for &m in i1.x_points().iter().chain(i2.x_points().iter()) {
                int3.add_point(m, p * i2.value(m) + (1.0 - p) * i1.value(m));
            }
            int1 = Some(int3);
        }
        let table_shape = int1.is_some();
        if let Some(i1) = &int1 {
            let log4 = libm::log(b.fineness + 1.0) / libm::log(4.0);
            for &m in i1.x_points() {
                let stag = t.blunt.value(m);
                table
                    .interpolator
                    .add_point(m, stag * libm::pow(i1.value(m) / stag, log4));
            }
        }
        let min = table.interpolator.x_points()[0];
        let min_value = table.interpolator.value(min);
        let cd_mach0 = 0.8 * pow2(wave_sinphi(b, m));
        let min_deriv = (table.interpolator.value(min + 0.01) - min_value) / 0.01;
        if min_value >= 0.001 && cd_mach0 < min_value - 0.01 && min_deriv > 0.01 {
            let bb = min * min_deriv / (min_value - cd_mach0);
            let a = (min_value - cd_mach0) / libm::pow(min, bb);
            let mut m = 0.0;
            while m < min {
                table
                    .interpolator
                    .add_point(m, a * libm::pow(m, bb) + cd_mach0);
                m += 0.05;
            }
        }
        let ogive_shape = b.shape == SHAPE_OGIVE && m.replaces(Term::OgiveJointSlope);
        table.apply_stubby_nose_floor(b, m, min, table_shape, ogive_shape);
        table
    }

    /// calculateFleemanNoseInterpolator: the M1 to 1.3 bridge around the Fleeman ogive wave-drag correlation.
    fn fleeman_nose_interpolator(&mut self, b: &BodyAero) -> Linear {
        let t = tables();
        let fn_ = b.length / (2.0 * b.aft_radius);
        let mul = 0.72 * pow2(b.shape_parameter - 0.5) + 0.82;
        self.fleeman_nose = true;
        self.fleeman_n = libm::pow(libm::atan(0.5 / fn_), 1.69) * mul;
        let cd_mach1_3 = (1.59 + 1.83 / (1.3 * 1.3)) * self.fleeman_n;
        let cd_mach1 = 0.30 * cd_mach1_3;
        let d1 = jmin(
            4.0 / (GAMMA + 1.0) * (1.0 - 0.5 * cd_mach1),
            CAL_BRIDGE_SLOPE_CAP * (cd_mach1_3 - cd_mach1) / 0.3,
        );
        let d2 = -2.0 * 1.83 / (1.3 * 1.3 * 1.3) * self.fleeman_n;
        let poly = t.conical_poly.interpolator(&[cd_mach1, cd_mach1_3, d1, d2]);
        let mut interp = Linear::default();
        let mut m = 1.0;
        while m < 1.3001 {
            interp.add_point(m, eval(m, &poly));
            m += 0.02;
        }
        interp
    }

    /// applyStubbyNoseFloor: a subsonic floor under a stubby table-shape nose, and, where the joint slope replaces
    /// upstream's, under a stubby ogive nose at every tabulated Mach.
    fn apply_stubby_nose_floor(
        &mut self,
        b: &BodyAero,
        m: &ModelSet,
        min: f64,
        table_shape: bool,
        ogive_shape: bool,
    ) {
        if !(table_shape || ogive_shape)
            || b.nose_shape == NOSE_NONE
            || !m.replaces(Term::NosePressureFloor)
        {
            return;
        }
        let fineness = b.fineness;
        if !(fineness > 0.0) || fineness >= STUBBY_NOSE_FINENESS_LIMIT {
            return;
        }
        let cone = 0.8 / (1.0 + 4.0 * fineness * fineness);
        let taper = 1.0 - pow2(fineness / STUBBY_NOSE_FINENESS_LIMIT);
        let floor = STUBBY_NOSE_ROUNDNESS * cone * taper;
        if !(floor > 0.0) {
            return;
        }
        let mut m = 0.0;
        while m <= min + 1e-9 {
            if self.interpolator.value(m) < floor {
                self.interpolator.add_point(m, floor);
            }
            m += 0.05;
        }
        if self.interpolator.value(min) < floor {
            self.interpolator.add_point(min, floor);
        }
        if ogive_shape {
            let xs: Vec<f64> = self.interpolator.x_points().to_vec();
            for x in xs {
                if self.interpolator.value(x) < floor {
                    self.interpolator.add_point(x, floor);
                }
            }
        }
    }

    fn max_mach(&self) -> f64 {
        let xs = self.interpolator.x_points();
        xs[xs.len() - 1]
    }
}

/// stagnationCpMax: the pitot pressure coefficient behind a normal shock.
fn stagnation_cp_max(m: f64) -> f64 {
    let m2 = m * m;
    let a = libm::pow(
        (GAMMA + 1.0) * (GAMMA + 1.0) * m2 / (4.0 * GAMMA * m2 - 2.0 * (GAMMA - 1.0)),
        GAMMA / (GAMMA - 1.0),
    );
    let b = (1.0 - GAMMA + 2.0 * GAMMA * m2) / (GAMMA + 1.0);
    (2.0 / (GAMMA * m2)) * (a * b - 1.0)
}

fn prandtl_meyer_nu(m: f64) -> f64 {
    let b2 = m * m - 1.0;
    if b2 <= 0.0 {
        return 0.0;
    }
    f64::sqrt(6.0) * libm::atan(f64::sqrt(b2 / 6.0)) - libm::atan(f64::sqrt(b2))
}

/// pmExpansionCp: the pressure coefficient behind a Prandtl-Meyer expansion, by a fixed 48-step bisection.
fn pm_expansion_cp(m: f64, theta: f64) -> f64 {
    if m <= 1.0 || theta <= 0.0 {
        return 0.0;
    }
    let nu_max = (f64::sqrt(6.0) - 1.0) * PI / 2.0;
    let nu2 = prandtl_meyer_nu(m) + theta;
    if nu2 >= nu_max - 1e-6 {
        return 2.0 / (GAMMA * m * m);
    }
    let mut lo = m;
    let mut hi = 60.0;
    for _ in 0..48 {
        let mid = 0.5 * (lo + hi);
        if prandtl_meyer_nu(mid) < nu2 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let m2 = 0.5 * (lo + hi);
    let c = (GAMMA - 1.0) / 2.0;
    let pressure_ratio = libm::pow(
        (1.0 + c * m * m) / (1.0 + c * m2 * m2),
        GAMMA / (GAMMA - 1.0),
    );
    (2.0 / (GAMMA * m * m)) * (1.0 - pressure_ratio)
}

/// SymmetricComponentCalc.calculatePressureCD. `nose` is the part's table, built on first need. On the rasaeroA model
/// (`Term::NosePressure` for a nose, `Term::BodyPressure` for a shoulder or a boat tail) a part of some length is
/// RASAero II's: no pressure drag below Mach 0.9, where the body's form factor holds it, and from Mach 1.05 its nose
/// wave drag, flare wave drag or boat-tail drag, a nose shape RASAero has no fit for keeping this model's own.
pub fn pressure_cd(
    b: &BodyAero,
    nose: &mut Option<NoseTable>,
    m: &ModelSet,
    mach: f64,
    stagnation: f64,
    base: f64,
    ref_area: f64,
) -> f64 {
    let is_nose = b.nose_shape != NOSE_NONE;
    let replaced = if is_nose {
        m.replaces(Term::NosePressure)
    } else {
        m.replaces(Term::BodyPressure)
    };
    if replaced && !equals(b.fore_radius, b.aft_radius) && b.length >= 0.001 {
        return rasaero::bridge(mach, |mm| {
            if mm < rasaero::SUPERSONIC_MACH {
                return 0.0;
            }
            let ras = if is_nose {
                rasaero::nose_wave_cd(b.shape, b.shape_parameter, mm, b.length, 2.0 * b.aft_radius)
                    .map(|cd| cd * b.frontal_area / ref_area)
            } else if b.aft_radius > b.fore_radius {
                Some(rasaero::flare_wave_cd(b, mm, ref_area))
            } else {
                Some(rasaero::boattail_cd(b, mm, ref_area))
            };
            let wave = ras.unwrap_or_else(|| {
                let base = drag::effective_base_cd(
                    mm,
                    m.replaces(Term::BaseDragCap),
                    m.replaces(Term::BaseDragFloor),
                );
                own_pressure_cd(b, nose, m, mm, stagnation_cd(mm), base, ref_area)
            });
            // RASAero adds a blunt tip's drag to any nose's wave drag.
            let tip = if is_nose {
                rasaero::tip_bluntness_cd(mm, b.tip_radius, b.aft_radius) * b.frontal_area
                    / ref_area
            } else {
                0.0
            };
            wave + tip
        });
    }
    own_pressure_cd(b, nose, m, mach, stagnation, base, ref_area)
}

/// calculatePressureCD as the models before the rasaero one compute it.
fn own_pressure_cd(
    b: &BodyAero,
    nose: &mut Option<NoseTable>,
    m: &ModelSet,
    mach: f64,
    stagnation: f64,
    base: f64,
    ref_area: f64,
) -> f64 {
    if equals(b.fore_radius, b.aft_radius) {
        return 0.0;
    }
    if b.length < 0.001 {
        if b.fore_radius < b.aft_radius {
            return stagnation * b.frontal_area / ref_area;
        }
        return base * b.frontal_area / ref_area;
    }
    if b.aft_radius < b.fore_radius {
        let mut cd_sub;
        if b.fineness >= 3.0 {
            cd_sub = 0.0;
        } else {
            cd_sub = base * b.frontal_area / ref_area;
            if b.fineness > 1.0 {
                cd_sub *= (3.0 - b.fineness) / 2.0;
            }
        }
        if !m.replaces(Term::BoattailWave) || mach <= BT_ONSET_MACH {
            return cd_sub;
        }
        let theta = jmin(libm::atan2(b.fore_radius - b.aft_radius, b.length), 0.349);
        let frontal_ratio = b.frontal_area / ref_area;
        let cd_peak = pm_expansion_cp(BT_TRUST_MACH, theta) * frontal_ratio;
        if mach >= BT_TRUST_MACH {
            return pm_expansion_cp(mach, theta) * frontal_ratio;
        }
        if mach >= BT_PLATEAU_MACH {
            return cd_peak;
        }
        let t = (mach - BT_ONSET_MACH) / (BT_PLATEAU_MACH - BT_ONSET_MACH);
        let s = t * t * (3.0 - 2.0 * t);
        return cd_sub * (1.0 - s) + cd_peak * s;
    }
    let table = nose.get_or_insert_with(|| NoseTable::build(b, m));
    let cd;
    if m.replaces(Term::NoseWaveBeyondTable) && mach > table.max_mach() {
        let m_end = table.max_mach();
        if table.fleeman_nose {
            cd = (1.59 + 1.83 / (mach * mach)) * table.fleeman_n;
        } else if table.analytic_nose {
            let mut coeff = 2.1;
            let t = clamp((mach - 4.0) / 4.0, 0.0, 1.0);
            if t > 0.0 {
                coeff = 2.1 * (1.0 - t) + stagnation_cp_max(mach) * t;
            }
            let s = wave_sinphi(b, m);
            cd = table.analytic_mul * (coeff * pow2(s) + 0.5 * s / safe_sqrt(mach * mach - 1.0));
        } else {
            cd = table.interpolator.value(m_end) * (1.59 + 1.83 / (mach * mach))
                / (1.59 + 1.83 / (m_end * m_end));
        }
    } else {
        cd = table.interpolator.value(mach);
    }
    cd * b.frontal_area / ref_area
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{MODEL_STUBBY_NOSE_FLOOR, MODEL_SUPERSONIC_AERO, NOSE_OTHER, SHAPE_NONE};

    fn nose(shape: u32, param: f64) -> BodyAero {
        let (length, radius) = (0.15, 0.025);
        let fineness = length / (2.0 * radius);
        BodyAero {
            nose_shape: NOSE_OTHER,
            shape,
            length,
            fore_radius: 0.0,
            aft_radius: radius,
            fineness,
            shape_parameter: param,
            sinphi: 1.0 / f64::sqrt(1.0 + 4.0 * pow2(fineness)),
            joint_sinphi: 1.0 / f64::sqrt(1.0 + 4.0 * pow2(fineness)),
            frontal_area: PI * pow2(radius),
            ..BodyAero::default()
        }
    }

    fn cd_at(b: &BodyAero, m: &ModelSet, mach: f64) -> f64 {
        let mut table = None;
        pressure_cd(
            b,
            &mut table,
            m,
            mach,
            stagnation_cd(mach),
            0.12,
            PI * pow2(0.025),
        )
    }

    #[test]
    fn a_tube_has_no_pressure_drag_and_a_short_disk_meets_the_stagnation_pressure() {
        let tube = BodyAero {
            shape: SHAPE_NONE,
            fore_radius: 0.02,
            aft_radius: 0.02,
            length: 0.3,
            ..BodyAero::default()
        };
        assert_eq!(cd_at(&tube, &ModelSet::default(), 0.5), 0.0);
        let disk = BodyAero {
            length: 0.0,
            fore_radius: 0.01,
            aft_radius: 0.02,
            frontal_area: 1.0,
            ..BodyAero::default()
        };
        assert_eq!(
            cd_at(&disk, &ModelSet::default(), 0.5),
            stagnation_cd(0.5) / (PI * pow2(0.025))
        );
    }

    #[test]
    fn every_nose_shape_rises_through_the_transonic_band() {
        for (shape, param) in [
            (SHAPE_CONICAL, 0.0),
            (SHAPE_OGIVE, 1.0),
            (SHAPE_ELLIPSOID, 0.0),
            (SHAPE_POWER, 0.5),
            (SHAPE_PARABOLIC, 0.75),
            (SHAPE_HAACK, 0.0),
        ] {
            let b = nose(shape, param);
            let sub = cd_at(&b, &ModelSet::default(), 0.5);
            let sup = cd_at(&b, &ModelSet::default(), 1.5);
            assert!(
                sup > sub && sup.is_finite(),
                "shape {shape}: {sub} -> {sup}"
            );
        }
    }

    #[test]
    fn the_supersonic_model_continues_past_the_table() {
        let flags = &ModelSet::of(&[MODEL_SUPERSONIC_AERO]);
        let b = nose(SHAPE_HAACK, 0.0);
        assert!(cd_at(&b, flags, 5.0) < cd_at(&b, &ModelSet::default(), 5.0));
        let ogive = nose(SHAPE_OGIVE, 1.0);
        assert!(cd_at(&ogive, flags, 2.0) != cd_at(&ogive, &ModelSet::default(), 2.0));
    }

    #[test]
    fn the_stubby_floor_lifts_only_a_stubby_table_nose() {
        let flags = &ModelSet::of(&[MODEL_STUBBY_NOSE_FLOOR]);
        let mut stubby = nose(SHAPE_HAACK, 0.0);
        stubby.fineness = 0.5;
        assert!(cd_at(&stubby, flags, 0.3) > cd_at(&stubby, &ModelSet::default(), 0.3));
        let long = nose(SHAPE_HAACK, 0.0);
        assert_eq!(
            cd_at(&long, flags, 0.3),
            cd_at(&long, &ModelSet::default(), 0.3)
        );
    }

    #[test]
    fn a_supersonic_boattail_follows_the_expansion() {
        let tail = BodyAero {
            shape: SHAPE_CONICAL,
            length: 0.05,
            fore_radius: 0.025,
            aft_radius: 0.018,
            fineness: 0.05 / (2.0 * 0.007),
            frontal_area: PI * (pow2(0.025) - pow2(0.018)),
            ..BodyAero::default()
        };
        let flags = &ModelSet::of(&[MODEL_SUPERSONIC_AERO]);
        assert!(cd_at(&tail, flags, 2.0) > 0.0);
        assert_eq!(
            cd_at(&tail, &ModelSet::default(), 2.0),
            cd_at(&tail, &ModelSet::default(), 0.5)
        );
        assert!(pm_expansion_cp(2.0, 0.1) > 0.0 && stagnation_cp_max(10.0) < 1.84);
    }
}
