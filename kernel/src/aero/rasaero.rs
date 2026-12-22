//! RASAero II's drag buildup and its Modified Barrowman lift, for the rasaeroA model's term replacements. Each formula is
//! the one RASAero II 1.0.2.0 uses (its section in the RASAero port's method reference is named), on astra's geometry.
//! RASAero works out its drag subsonic to Mach 0.9 and supersonic from Mach 1.05 and joins its totals with a straight
//! line between; `bridge` does the same for each term.
use super::math::{jmax, jmin, pow2, safe_sqrt};
use crate::layout::{
    AIRFOIL_BICONVEX, AIRFOIL_DOUBLEWEDGE, AIRFOIL_HEXAGONAL, AIRFOIL_HEXBLUNTBASE, AIRFOIL_NACA,
    AIRFOIL_NONE, AIRFOIL_SINGLEWEDGE, BodyAero, CROSS_AIRFOIL, CROSS_ROUNDED, CROSS_SQUARE,
    FinAero, NOSE_NONE, SHAPE_CONICAL, SHAPE_ELLIPSOID, SHAPE_HAACK, SHAPE_OGIVE, SHAPE_PARABOLIC,
    SHAPE_POWER,
};
use core::f64::consts::PI;

/// Where RASAero II's subsonic buildup ends and its supersonic one starts (aero_1.e_946).
pub const SUBSONIC_MACH: f64 = 0.9;
pub const SUPERSONIC_MACH: f64 = 1.05;

/// Section 4.5: a blunt nose tip's drag on the nose's base area, `(Cp_max / 2) (r_t / R)^2` (aero_2.g_1723), supersonic
/// only as RASAero adds it to the wave drag.
pub fn tip_bluntness_cd(mach: f64, tip_radius: f64, base_radius: f64) -> f64 {
    if !(tip_radius > 0.0) || !(base_radius > 0.0) {
        return 0.0;
    }
    cp_max(mach) / 2.0 * pow2(tip_radius / base_radius)
}

/// A term subsonic to Mach 0.9 and supersonic from 1.05, the straight line between the two ends in the gap.
pub fn bridge(mach: f64, mut f: impl FnMut(f64) -> f64) -> f64 {
    if mach <= SUBSONIC_MACH || mach >= SUPERSONIC_MACH {
        return f(mach);
    }
    let t = (mach - SUBSONIC_MACH) / (SUPERSONIC_MACH - SUBSONIC_MACH);
    (1.0 - t) * f(SUBSONIC_MACH) + t * f(SUPERSONIC_MACH)
}

/// The Prandtl-Glauert beta RASAero's supersonic charts read: at the Mach given, or 1.05 below it.
pub fn supersonic_beta(mach: f64) -> f64 {
    let m = jmax(mach, SUPERSONIC_MACH);
    safe_sqrt(m * m - 1.0)
}

/// How far a subsonic-only term still counts: 1 to Mach 0.9, 0 from 1.05, linear between.
pub fn subsonic_weight(mach: f64) -> f64 {
    if mach <= SUBSONIC_MACH {
        1.0
    } else if mach >= SUPERSONIC_MACH {
        0.0
    } else {
        (SUPERSONIC_MACH - mach) / (SUPERSONIC_MACH - SUBSONIC_MACH)
    }
}

/// Section 4.1: the pitot pressure coefficient behind a normal shock.
pub fn cp_max(mach: f64) -> f64 {
    let m2 = mach * mach;
    2.0 / (1.4 * m2) * (libm::pow(2.4 / (2.8 * m2 - 0.4), 2.5) * libm::pow(1.2 * m2, 3.5) - 1.0)
}

/// Section 4.1: a body base's pressure coefficient, supersonic.
pub fn body_base_cp(mach: f64) -> f64 {
    if mach <= 1.15 {
        -0.21
    } else if mach <= 6.0 {
        -(0.34464 - 0.14358 * mach + 0.024909 * mach * mach - 0.0015993 * mach * mach * mach)
    } else if mach < 7.0 {
        -(0.0344 - 0.0108 * (mach - 6.0))
    } else {
        2.0 / (1.4 * mach * mach)
            * (0.7747226539790469 * libm::pow(mach, -2.8) * (2.8 * mach * mach - 0.4) / 2.4 - 1.0)
    }
}

/// Section 4.1 (aero_2.a_2727): a fin trailing edge's base pressure coefficient, supersonic.
pub fn fin_base_cp(mach: f64) -> f64 {
    if mach < 1.19 {
        -0.46
    } else if mach <= 3.0 {
        -(1.2622 - 0.98895 * mach + 0.30409 * mach * mach - 0.033885 * mach * mach * mach)
    } else if mach <= 5.0 {
        -(0.117 - 0.06 * (mach - 3.0) / 2.0)
    } else {
        -1.43 / (mach * mach)
    }
}

/// Section 4.3 (aero_1.c_1471): the skin friction coefficient at Reynolds number `re` on a run of `length` with
/// roughness `k` (same units), compressibility included. `floor` is the least Reynolds number counted; `turbulent`
/// is RASAero's fully turbulent flag, without it the boundary layer is laminar to 5e5 and transitional above.
pub fn skin_friction(re: f64, mach: f64, length: f64, k: f64, floor: f64, turbulent: bool) -> f64 {
    let mut re = jmax(re, floor);
    if k > 0.0 && length > 0.0 {
        let c = if mach < 1.0 {
            34.8 + 7.2 * mach
        } else if mach < 2.0 {
            42.0 + 47.6 * (mach - 1.0)
        } else if mach < 3.0 {
            89.6 + 90.4 * (mach - 2.0)
        } else {
            180.0
        };
        let cutoff = c * libm::pow(length / k, 1.056);
        if cutoff > 2.58e6 || turbulent || cutoff < 182_500.0 {
            re = jmin(re, cutoff);
        } else if re >= 5e5 {
            re = 2.58e6;
        } else if re >= 182_500.0 {
            re = 182_500.0;
        }
    }
    let turbulent_cf = || 0.455 / libm::pow(libm::log10(re), 2.58);
    let cf = if turbulent {
        turbulent_cf()
    } else if re >= 5e5 {
        turbulent_cf() - 1700.0 / re
    } else {
        1.328 / safe_sqrt(re)
    };
    cf * friction_compressibility(mach)
}

/// Section 4.3: the friction compressibility factor, none below Mach 1.05.
pub fn friction_compressibility(mach: f64) -> f64 {
    if mach < SUPERSONIC_MACH {
        1.0
    } else if mach <= 2.0 {
        1.0 - 0.256 * (mach - 1.0)
    } else if mach <= 10.0 {
        1.0 / libm::pow(1.0 + 0.144 * mach * mach, 0.65)
    } else {
        0.1691
    }
}

/// Section 4.4: Hoerner's body form factor `1 + 60/F^3 + 0.0025 F` on the body's friction, `F` its length over its
/// largest diameter. Subsonic only: supersonic, nose wave drag takes its place.
pub fn body_form_factor(mach: f64, fineness: f64) -> f64 {
    if mach >= SUPERSONIC_MACH || !(fineness > 0.0) {
        return 1.0;
    }
    1.0 + 60.0 / (fineness * fineness * fineness) + 0.0025 * fineness
}

/// Section 4.4 and 4.7: a body base's drag coefficient on the base's own area. Subsonic, Hoerner's
/// `0.029 / sqrt(CD_f)` with the body's friction and form drag `body_friction` (on the reference area) put on the base
/// area; supersonic, `-Cp_b`, behind a boat tail scaled by the cube of aft over fore diameter, the boat tail's slope at
/// most 17.5 degrees (a steeper one counts as a 17.5 degree one of its length). RASAero applies the boat-tail scaling
/// only when the last part of its list is the boat tail; here every narrowing part's base has it. From Mach 1.3 to 4
/// `-Cp_b` is at least NASA TR R-100's measured base drag (`drag::r100_base_cd`), astra's own.
pub fn body_base_cd(
    b: &BodyAero,
    mach: f64,
    base_area: f64,
    ref_area: f64,
    body_friction: f64,
) -> f64 {
    if !(base_area > 0.0) {
        return 0.0;
    }
    if mach < SUPERSONIC_MACH {
        if !(body_friction > 0.0) {
            return 0.0;
        }
        return 0.029 * safe_sqrt(base_area / ref_area) / safe_sqrt(body_friction);
    }
    // RASAero's base pressure, at least NASA TR R-100's measured base drag (Mach 1.3 to 4), as the MMRocket model's
    // floor holds it: RASAero's fit dips up to 2.6 % under the measurements between Mach 1.7 and 3.
    let mut cp = -body_base_cp(mach);
    if let Some(r100) = crate::aero::drag::r100_base_cd(mach) {
        cp = jmax(cp, r100);
    }
    let (fore, aft) = (b.fore_radius, b.aft_radius);
    if b.length > 0.0 && aft < fore && fore > 0.0 {
        let max_slope = libm::tan(17.5 * PI / 180.0);
        let d_b = if (fore - aft) / b.length > max_slope {
            jmax(fore - b.length * max_slope, 0.0)
        } else {
            aft
        };
        // -Cp_b (d_b / d_f)^3 on the fore area, put on the base area.
        let fore_area = PI * fore * fore;
        return cp * libm::pow(d_b / fore, 3.0) * fore_area / base_area;
    }
    cp
}

/// Section 4.5 (aero_2.g_1723): a nose's wave drag coefficient on its base area, from RASAero's fits in
/// `K = M D_n / L_n`, `(c0 + c1 K + c2 K^2) / (0.7 M^2)`. None for a shape RASAero has no fit for: an ogive other than
/// the tangent one, a Haack series past LV-Haack, a parabolic series other than the full parabola. Supersonic only.
pub fn nose_wave_cd(shape: u32, param: f64, mach: f64, length: f64, diameter: f64) -> Option<f64> {
    if !(length > 0.0) || !(diameter > 0.0) {
        return None;
    }
    let k = mach * diameter / length;
    let fit = |c: (f64, f64, f64)| (c.0 + c.1 * k + c.2 * k * k) / (0.7 * mach * mach);
    let split = |at: f64, low: (f64, f64, f64), high: (f64, f64, f64)| {
        fit(if k <= at { low } else { high })
    };
    let conical = || {
        split(
            1.4792,
            (0.016351, 0.11179, 0.38354),
            (0.080555, 0.12364, 0.34619),
        )
    };
    let von_karman = || {
        split(
            1.8203,
            (-0.0070281, 0.084717, 0.40673),
            (0.1653, -0.045249, 0.42612),
        )
    };
    let lv_haack = || split(1.3725, (0.0027, 0.1113, 0.5407), (0.228, -0.1035, 0.5776));
    match shape {
        SHAPE_CONICAL => Some(conical()),
        SHAPE_OGIVE if param >= 1.0 - 1e-9 => Some(split(
            1.1053,
            (0.013881, 0.016821, 0.57574),
            (0.098737, 0.043618, 0.48204),
        )),
        SHAPE_HAACK if param <= 1e-9 => Some(von_karman()),
        SHAPE_HAACK if param <= 1.0 / 3.0 + 1e-9 => {
            let t = param * 3.0;
            Some((1.0 - t) * von_karman() + t * lv_haack())
        }
        SHAPE_PARABOLIC if param >= 1.0 - 1e-9 => Some(fit((0.0097, 0.1139, 0.4955))),
        SHAPE_ELLIPSOID => Some(fit((0.1088, 0.0501, 0.5395))),
        SHAPE_POWER if (0.0..=1.0).contains(&param) => {
            Some(power_law_wave(param, mach, &fit, &conical))
        }
        _ => None,
    }
}

/// Section 4.5's power law: linear in the exponent between RASAero's curves, the cone at 1, and below 0.1 toward the
/// flat face's `0.9 Cp_max - 0.2` (`- 1.43 / M^2` above Mach 2.67).
fn power_law_wave(
    n: f64,
    mach: f64,
    fit: &dyn Fn((f64, f64, f64)) -> f64,
    conical: &dyn Fn() -> f64,
) -> f64 {
    const ROWS: [(f64, (f64, f64, f64)); 9] = [
        (0.1, (0.5396, 0.2237, 5.977)),
        (0.2, (0.1349, -0.0915, 3.4669)),
        (0.3, (0.0221, 0.0982, 1.6917)),
        (0.4, (0.0106, 0.108, 0.8582)),
        (0.5, (0.0097, 0.1139, 0.4955)),
        (0.666, (0.1332, -0.1705, 0.3994)),
        (0.75, (0.0126, 0.092, 0.3152)),
        (0.8, (0.0096, 0.1146, 0.305)),
        (0.9, (0.0165, 0.1189, 0.3198)),
    ];
    if n < ROWS[0].0 {
        let flat = if mach <= 2.67 {
            0.9 * cp_max(mach) - 0.2
        } else {
            0.9 * cp_max(mach) - 1.43 / (mach * mach)
        };
        let t = n / ROWS[0].0;
        return (1.0 - t) * flat + t * fit(ROWS[0].1);
    }
    for w in ROWS.windows(2) {
        if n <= w[1].0 {
            let t = (n - w[0].0) / (w[1].0 - w[0].0);
            return (1.0 - t) * fit(w[0].1) + t * fit(w[1].1);
        }
    }
    let last = ROWS[ROWS.len() - 1];
    let t = (n - last.0) / (1.0 - last.0);
    (1.0 - t) * fit(last.1) + t * conical()
}

/// Section 4.9 (aero_2.c_2207): a flare's wave drag on the reference area, its virtual cone's conical-nose drag on the
/// added area. Supersonic only.
pub fn flare_wave_cd(b: &BodyAero, mach: f64, ref_area: f64) -> f64 {
    let (fore, aft) = (b.fore_radius, b.aft_radius);
    if !(aft > fore) || !(b.length > 0.0) {
        return 0.0;
    }
    let virtual_length = aft * b.length / (aft - fore);
    nose_wave_cd(SHAPE_CONICAL, 0.0, mach, virtual_length, 2.0 * aft).unwrap_or(0.0)
        * PI
        * (aft * aft - fore * fore)
        / ref_area
}

/// Section 4.9 (aero_2.a_2351): a boat tail's drag on the reference area,
/// `(0.001 theta + 0.00071 theta^2) / M (1 - (d_a/d_f)^p)` on its fore area with theta its own slope in degrees, at
/// most 17.5. RASAero takes the slope of the last part of its list, which leaves a boat tail with more body behind it
/// at none. Supersonic only.
pub fn boattail_cd(b: &BodyAero, mach: f64, ref_area: f64) -> f64 {
    let (fore, aft) = (b.fore_radius, b.aft_radius);
    if !(aft < fore) || !(b.length > 0.0) {
        return 0.0;
    }
    let mut theta = libm::atan((fore - aft) / b.length) * 180.0 / PI;
    let mut d_ratio = aft / fore;
    if theta > 17.5 {
        theta = 17.5;
        d_ratio = jmax(fore - b.length * libm::tan(17.5 * PI / 180.0), 0.0) / fore;
    }
    let p = if mach <= 3.0 {
        4.0
    } else if mach < 4.0 {
        4.0 - (mach - 3.0)
    } else {
        3.0
    };
    (0.001 * theta + 0.00071 * theta * theta) / mach
        * (1.0 - libm::pow(d_ratio, p))
        * PI
        * fore
        * fore
        / ref_area
}

/// A fin's mean chord (area over span, RASAero's "MAC"), root and tip chords.
fn chords(f: &FinAero) -> (f64, f64, f64) {
    let chord = f.fin_area / f.span;
    let root = f.root_trail - f.root_lead;
    (chord, root, jmax(2.0 * chord - root, 0.0))
}

/// The airfoil RASAero sees: a named airfoil section, or none.
fn airfoil(f: &FinAero) -> u32 {
    if f.cross_section == CROSS_AIRFOIL {
        f.airfoil
    } else {
        AIRFOIL_NONE
    }
}

/// Section 3.4: the cosine of the sweep of the line at RASAero's "max thickness" chord fraction (the leading wedge over
/// the mean chord for wedge sections, 0.25 for NACA, 0 otherwise), limited to 1.569 rad.
pub fn thickness_sweep_cos(f: &FinAero, leading_wedge: f64) -> f64 {
    let cos_le = f.cos_gamma_lead;
    let (chord, root, tip) = chords(f);
    let tan_le = safe_sqrt(1.0 - pow2(cos_le)) / cos_le;
    let fraction = match airfoil(f) {
        AIRFOIL_NACA => 0.25,
        AIRFOIL_NONE => 0.0,
        _ => leading_wedge / chord,
    };
    let tan_t = (f.span * tan_le + fraction * (tip - root)) / f.span;
    jmax(libm::cos(libm::atan(tan_t)), libm::cos(1.569))
}

/// RASAero's 2.7 times on a rounded or square fin's fit with a turbulent boundary layer, to Reynolds number 5e5,
/// tapering to 1 at 2.58e6.
fn turbulent_fit_factor(re: f64) -> f64 {
    if re <= 5e5 {
        2.7
    } else if re <= 2.58e6 {
        2.7 - 8.173e-7 * (re - 5e5)
    } else {
        1.0
    }
}

/// Section 4.6: one fin's friction drag on the reference area, its profile drag and its interference friction (the
/// panel continued into the body to the axis). `re` is the body's Reynolds number on `length` at this Mach, `k` the
/// fin's roughness. Square fins are fully turbulent, and every fin is where the design is (`fully_turbulent`); a rounded
/// or square fin's fit then takes RASAero's turbulent factor at every Mach, where RASAero gives a square fin it below
/// Mach 1.05 only when the design is fully turbulent (its bug 11).
pub fn fin_friction_cd(
    f: &FinAero,
    mach: f64,
    re: f64,
    length: f64,
    k: f64,
    ref_area: f64,
    fully_turbulent: bool,
) -> f64 {
    if f.fin_area <= 0.0 || f.span <= 0.0 || !(length > 0.0) {
        return 0.0;
    }
    let (chord, root, tip) = chords(f);
    let tc = f.thickness / chord;
    let area = f.fin_area;
    let r = f.body_radius;
    // The panel's extension to the body axis (l - am), a trapezoid by the panel's own taper.
    let inner = r * (root + (root - tip) * r / (2.0 * f.span));
    let turbulent = fully_turbulent || f.cross_section == CROSS_SQUARE;
    let re_fin = re * chord / length;
    let floor = 1e4 * chord / length;
    let cf = skin_friction(re_fin, mach, chord, k, floor, turbulent);
    let fit_factor = |turbulent: bool| {
        if turbulent {
            turbulent_fit_factor(jmax(re_fin, floor))
        } else {
            1.0
        }
    };
    let fit = match f.cross_section {
        CROSS_ROUNDED => {
            Some(0.02 + 0.02 * (tc - 0.04) / 0.04 - 0.29 * f.thickness * f.span / area)
        }
        CROSS_SQUARE => {
            Some(0.028 + 0.06 * (tc - 0.032) / 0.068 - 0.29 * f.thickness * f.span / area)
        }
        _ => None,
    };
    if mach < SUPERSONIC_MACH {
        let profile = match fit {
            Some(v) => v * fit_factor(turbulent),
            None => {
                let le = f.airfoil_le_diamond;
                let wedge = matches!(
                    airfoil(f),
                    AIRFOIL_DOUBLEWEDGE | AIRFOIL_HEXAGONAL | AIRFOIL_HEXBLUNTBASE
                );
                let a = if (wedge && le / chord < 0.3)
                    || matches!(airfoil(f), AIRFOIL_NACA | AIRFOIL_NONE)
                {
                    2.0
                } else {
                    1.2
                };
                2.0 * cf * (1.0 + a * tc + 100.0 * pow2(pow2(tc)))
            }
        };
        let cos_t = thickness_sweep_cos(f, leading_wedge(f, chord));
        let fm = if mach <= 0.25 {
            1.044
        } else if mach <= 0.6 {
            1.044 + 0.231 * (mach - 0.25)
        } else if mach <= 0.9 {
            1.125 + 0.634 * (mach - 0.6)
        } else {
            1.0
        } * libm::pow(cos_t, 0.28);
        let n = profile * area / ref_area * fm;
        return n + n * inner / area;
    }
    match fit {
        Some(v) => {
            let i = v * fit_factor(turbulent) * friction_compressibility(mach) * area / ref_area;
            i + i * inner / area
        }
        None => 2.0 * cf * (area + inner) / ref_area,
    }
}

/// The leading wedge RASAero measures a section's thickness line from (section 3.4): the leading diamond length, a
/// single wedge's chord, half a biconvex's chord.
pub fn leading_wedge(f: &FinAero, chord: f64) -> f64 {
    match airfoil(f) {
        AIRFOIL_SINGLEWEDGE => chord,
        AIRFOIL_BICONVEX => chord / 2.0,
        AIRFOIL_DOUBLEWEDGE | AIRFOIL_HEXAGONAL | AIRFOIL_HEXBLUNTBASE => {
            let le = f.airfoil_le_diamond;
            if le > 0.0 { le } else { chord / 3.0 }
        }
        _ => 0.0,
    }
}

/// Section 4.6 (aero_2.a_2727): one fin's trailing-edge base drag on the reference area, for the sections with a blunt
/// trailing edge (single wedge, hexagonal blunt base, square, rounded): `0.29 t s` subsonic, `-Cp_bf t s` supersonic.
pub fn fin_base_cd(f: &FinAero, mach: f64, ref_area: f64) -> f64 {
    let blunt = matches!(f.cross_section, CROSS_SQUARE | CROSS_ROUNDED)
        || matches!(airfoil(f), AIRFOIL_SINGLEWEDGE | AIRFOIL_HEXBLUNTBASE);
    if !blunt || f.fin_area <= 0.0 {
        return 0.0;
    }
    let cp = if mach < SUPERSONIC_MACH {
        0.29
    } else {
        -fin_base_cp(mach)
    };
    cp * f.thickness * f.span / ref_area
}

/// Section 5.1's Modified Barrowman nose and flare: a nose's CNa grows by `((L_n + L_a) / L_n)^0.1` with `L_a` the body
/// tube behind it to the next transition, and its CP moves to `L_n + L_a - (1 - f)(L_n + k L_a)`, `f` its own CP over
/// its length and `k` RASAero's factor for the shape; a flare's is its virtual cone's
/// `2 (((L_v + L_a) / L_v)^0.1 A_aft - A_fore)`, at its aft end. Returns the part's (CP in its frame, CNa before the
/// reference area), or None for any other part.
pub fn modified_barrowman_body(b: &BodyAero) -> Option<(f64, f64)> {
    let la = b.afterbody_length;
    if b.is_tube != 0 || !(b.length > 0.0) {
        return None;
    }
    if b.nose_shape != NOSE_NONE {
        let ln = b.length;
        let k = match b.shape {
            SHAPE_CONICAL => 2.8,
            SHAPE_OGIVE => 1.75,
            SHAPE_HAACK => 1.85 + (1.65 - 1.85) * jmin(b.shape_parameter * 3.0, 1.0),
            SHAPE_PARABOLIC => 1.85,
            SHAPE_ELLIPSOID => 1.4,
            SHAPE_POWER => 1.9 * b.shape_parameter + 0.9,
            _ => 1.75,
        };
        let f = b.cp / ln;
        let x = ln + la - (1.0 - f) * (ln + k * la);
        return Some((x, b.cna * libm::pow((ln + la) / ln, 0.1)));
    }
    let (fore, aft) = (b.fore_radius, b.aft_radius);
    if aft > fore && fore > 0.0 {
        let lv = aft * b.length / (aft - fore);
        let cna = 2.0 * PI * (libm::pow((lv + la) / lv, 0.1) * aft * aft - fore * fore);
        return Some((b.length, cna));
    }
    None
}

/// Section 5.2's Modified Barrowman fin count factor against a CNa that grows with the fin count: `4 F_N / N` with
/// RASAero's `F_N` (3 to 8 fins), None for other counts.
pub fn modified_barrowman_fin_count(n: u32) -> Option<f64> {
    let f_n = match n {
        3 => 0.866,
        4 => 1.0,
        5 => 1.5388,
        6 => 1.7321,
        7 => 2.1906,
        8 => 2.4142,
        _ => return None,
    };
    Some(4.0 * f_n / n as f64)
}

/// Sections 5.2 and 5.4: one fin's Modified Barrowman (CP in the fin set's frame, CNa per reference area before the
/// roll angle's `sin^2`), or None for a degenerate fin (aero_2.d_2829, aero_3.l_3116).
///
/// Barrowman's incompressible panel `2 pi s^2 / (1 + sqrt(1 + (2 l_m / (c_r + c_t))^2))` at every subsonic Mach, its
/// mid-chord line from the fin's own sweep, times `K_T(B) = 1 + 0.803 tau + 0.201 tau^2` at Barrowman's quarter MAC and
/// the carryover `K_B(T) = (1 + tau)^2 - K_T(B)` at the root's quarter chord, `tau = r / (r + s)`, and RASAero's fin
/// count factor `4 F_N / N`. RASAero gives other counts than 3 to 8 `F_N = 1`, which counts two fins as four (its
/// bug); those keep `count_factor`, the fin count factor astra would use.
pub fn modified_barrowman_fin(f: &FinAero, count_factor: f64, ref_area: f64) -> Option<(f64, f64)> {
    let s = f.span;
    let (_, root, tip) = chords(f);
    if !(s > 0.0) || !(root > 0.0) || !(f.cos_gamma > 0.0) || !(f.fin_area > 0.0) {
        return None;
    }
    let slope = 2.0 * PI * s * s
        / (1.0 + safe_sqrt(1.0 + pow2(s * s / (f.fin_area * f.cos_gamma))))
        / ref_area;
    let tau = f.body_radius / (f.body_radius + s);
    let k_fin = 1.0 + 0.803 * tau + 0.201 * tau * tau;
    let k_body = pow2(1.0 + tau) - k_fin;
    let count = modified_barrowman_fin_count(f.interference_fin_count).unwrap_or(count_factor);
    let cos_le = f.cos_gamma_lead;
    let tan_le = if cos_le > 0.0 {
        safe_sqrt(1.0 - pow2(cos_le)) / cos_le
    } else {
        0.0
    };
    let x_s = if f.mac_lead < f.root_lead {
        -tan_le
    } else {
        tan_le
    } * s;
    let sum = root + tip;
    let x_fin =
        f.root_lead + x_s * (root + 2.0 * tip) / (3.0 * sum) + (sum - root * tip / sum) / 6.0;
    let x_body = f.root_lead + 0.25 * root;
    let x = (k_fin * x_fin + k_body * x_body) / (k_fin + k_body);
    Some((x, slope * (k_fin + k_body) * count))
}

/// Section 5.3's nose shape families for the supersonic charts.
#[derive(Clone, Copy, PartialEq)]
enum NoseFamily {
    Ogive,
    Haack,
    Cone,
}

/// Section 5.3: a nose's supersonic CNa on its base area (aero_2.c_1857), of `x = beta / (L_n / D_n)` and the
/// afterbody `a = L_a / D_n` (to 10).
fn nose_chart_cna(family: NoseFamily, x: f64, a: f64) -> f64 {
    let a = jmin(a, 10.0);
    let y = 1.0 / x;
    match family {
        NoseFamily::Ogive => {
            let g = 0.21 * a - 0.0111 * a * a;
            if x <= 0.5 {
                1.99 + 1.61 * x - 0.985 * x * x
            } else if x <= 0.7 {
                1.99 + 1.61 * x - 0.985 * x * x + g * (1.167 * (x - 0.5))
            } else if x <= 1.0 {
                2.635 - 0.704 * (x - 0.7) + g * (0.233 + 2.3 * (x - 0.7))
            } else {
                1.735 + 0.689 * y + g * (2.804 * y - 1.882 * y * y)
            }
        }
        NoseFamily::Haack => {
            let g = 0.227 * a - 0.0128 * a * a;
            if x <= 0.5 {
                1.91 + 1.513 * x - 1.24 * x * x
            } else if x <= 0.8 {
                1.91 + 1.513 * x - 1.24 * x * x + g * (2.142 * (x - 0.5))
            } else if x <= 1.0 {
                2.328 - 0.358 * (x - 0.8) + g * (0.643 + 2.4 * (x - 0.8))
            } else {
                1.757 + 0.5 * y + g * (-0.247 + 2.593 * y - 1.223 * y * y)
            }
        }
        NoseFamily::Cone => {
            let g = 0.3 * a - 0.0283 * a * a + 0.0008 * a * a * a;
            if x <= 0.15 {
                2.0
            } else if x <= 1.0 {
                2.0 - 0.147 * (x - 0.15) + g * (1.323 * (x - 0.15))
            } else if y <= 0.35 {
                2.0 + g * (3.443 * y)
            } else if y <= 0.7 {
                2.0 + g * (-1.117 + 9.733 * y - 9.312 * y * y + 1.305 * y * y * y)
            } else {
                2.0 - 0.417 * (y - 0.7) + g * (1.58 - 1.518 * (y - 0.7))
            }
        }
    }
}

/// Section 5.4: a nose's supersonic CP as a fraction of its length (aero_2.a_2066), of `x` and `a` as in
/// `nose_chart_cna` (`a` to 25 for the ogive and Haack families, 10 for the cone).
fn nose_chart_cp(family: NoseFamily, x: f64, a: f64) -> f64 {
    let y = 1.0 / x;
    match family {
        NoseFamily::Ogive => {
            let a = jmin(a, 25.0);
            let g = 0.1236 * a - 0.00232 * a * a;
            if x <= 0.5 {
                0.465 + 0.215 * x - 0.145 * x * x
            } else if x <= 0.7 {
                0.465 + 0.215 * x - 0.145 * x * x + g * (0.698 * (x - 0.5))
            } else if x <= 1.0 {
                0.545 + 0.0052 * (x - 0.7) + g * (0.14 + 0.734 * (x - 0.7))
            } else {
                0.464 + 0.082 * y + g * (1.878 * y - 2.305 * y * y + 0.787 * y * y * y)
            }
        }
        NoseFamily::Haack => {
            let a = jmin(a, 25.0);
            let g = 0.1242 * a - 0.00235 * a * a;
            if x <= 0.5 {
                0.507 + 0.097 * x - 0.059 * x * x
            } else if x <= 0.8 {
                0.507 + 0.097 * x - 0.059 * x * x + g * (0.75 * (x - 0.5))
            } else if x <= 1.0 {
                0.547 + g * (0.226 + 0.775 * (x - 0.8))
            } else if y <= 0.45 {
                0.52 + g * (0.09 + 0.935 * y - 0.619 * y * y)
            } else {
                0.52 + 0.049 * (y - 0.45) + g * (0.11 + 0.89 * y - 0.619 * y * y)
            }
        }
        NoseFamily::Cone => {
            let a = jmin(a, 10.0);
            let g = 0.209 * a - 0.0109 * a * a;
            if x <= 0.5 {
                0.666
            } else if x <= 1.0 {
                0.666 + g * (0.468 * (x - 0.5))
            } else if y <= 0.25 {
                0.695 - 0.058 * y + g * (0.305 + 0.795 * y)
            } else if y <= 0.5 {
                0.695 - 0.058 * y + g * (0.24 + 1.429 * y - 1.503 * y * y)
            } else if y <= 0.7 {
                0.666 + g * (0.269 + 1.371 * y - 1.503 * y * y)
            } else {
                0.666 + g * (1.1 - 0.862 * y)
            }
        }
    }
}

/// Sections 5.3 and 5.4: a body part's supersonic (CP in its frame, CNa before the reference area) at `beta`, or None
/// for a tube.
///
/// A nose reads the charts of its family (ogive, parabolic, ellipsoid and power law the tangent ogive's, Haack its
/// own, cone its own) at `x = beta / (L_n / D_n)` and its afterbody, on its base area. A power law from n = 0.75 blends
/// into the cone, which it becomes at n = 1, where RASAero's blend reads the ogive chart twice (its bug). A flare is
/// its virtual cone's CNa on the aft area less the tip cone's on the fore area, both on the cone chart, at its aft
/// end (aero_2.b_2243, f_2333). A boat tail is `-(0.0084969 + 2.0498 z - 0.68455 z^2 + 0.075355 z^3)` on its fore area
/// times `1 - (d_aft / d_fore)^2`, `z = (L / d_fore) / beta`, the slender-body -2 from z = 2.1491, at 0.55 of its length
/// (aero_2.d_2428, j_2462).
pub fn supersonic_body(b: &BodyAero, beta: f64) -> Option<(f64, f64)> {
    let (fore, aft, length) = (b.fore_radius, b.aft_radius, b.length);
    if b.is_tube != 0 || !(length > 0.0) {
        return None;
    }
    let la = b.afterbody_length;
    if b.nose_shape != NOSE_NONE {
        if !(aft > 0.0) {
            return None;
        }
        let d = 2.0 * aft;
        let x = beta / (length / d);
        let a = la / d;
        let chart = |family| (nose_chart_cp(family, x, a), nose_chart_cna(family, x, a));
        let (f, k) = match b.shape {
            SHAPE_CONICAL => chart(NoseFamily::Cone),
            SHAPE_HAACK => chart(NoseFamily::Haack),
            SHAPE_POWER if b.shape_parameter > 0.75 => {
                let (f0, k0) = chart(NoseFamily::Ogive);
                let (f1, k1) = chart(NoseFamily::Cone);
                let w = jmin((b.shape_parameter - 0.75) / 0.25, 1.0);
                (f0 + w * (f1 - f0), k0 + w * (k1 - k0))
            }
            _ => chart(NoseFamily::Ogive),
        };
        return Some((f * length, k * PI * aft * aft));
    }
    if aft > fore && fore > 0.0 {
        let x = beta / (length / (2.0 * (aft - fore)));
        let full = nose_chart_cna(NoseFamily::Cone, x, la / (2.0 * aft));
        let tip = nose_chart_cna(NoseFamily::Cone, x, 0.0);
        return Some((length, PI * (full * aft * aft - tip * fore * fore)));
    }
    if fore > aft && fore > 0.0 {
        let z = length / (2.0 * fore) / beta;
        let k = if z >= 2.1491 {
            2.0
        } else {
            0.0084969 + 2.0498 * z - 0.68455 * z * z + 0.075355 * z * z * z
        };
        return Some((
            0.55 * length,
            -k * (1.0 - pow2(aft / fore)) * PI * fore * fore,
        ));
    }
    None
}

/// Section 5.3's fin CNa per radian on the exposed panel's area, times `beta` for a supersonic leading edge or
/// `tan(LE)` for a subsonic one (aero_3.e_2883): `t = tan(LE) / beta`, `m = AR tan(LE)`, `taper` to 1.
fn fin_chart(t: f64, n: f64, m: f64, taper: f64) -> f64 {
    let cubic = |c: [f64; 4]| c[0] + c[1] * t + c[2] * t * t + c[3] * t * t * t;
    let lerp = |a: f64, b: f64, w: f64| a + (b - a) * w;
    if t <= 1.0 {
        const FITS: [(f64, [f64; 4]); 8] = [
            (0.25, [4.025, -10.145, 9.709, -3.147]),
            (0.5, [4.019, -2.855, -3.73, 3.498]),
            (1.0, [3.997, -0.721, -2.793, 1.468]),
            (2.0, [3.991, -0.375, -0.193, -0.409]),
            (3.0, [3.992, -0.227, 1.131, -1.361]),
            (4.0, [4.007, -0.754, 3.099, -2.41]),
            (5.0, [4.007, -0.595, 3.111, -2.185]),
            (6.0, [4.017, -0.95, 4.661, -3.241]),
        ];
        if m <= FITS[0].0 {
            return cubic(FITS[0].1);
        }
        for pair in FITS.windows(2) {
            let ((m0, c0), (m1, c1)) = (pair[0], pair[1]);
            if m <= m1 {
                return lerp(cubic(c0), cubic(c1), (m - m0) / (m1 - m0));
            }
        }
        return cubic(FITS[7].1);
    }
    // A subsonic leading edge: n = beta / tan(LE).
    let g = if n > 0.4 && n <= 1.0 {
        3.75 - 0.736 * ((n - 0.4) / 0.6)
    } else {
        3.137 + 0.613 * (n / 0.4)
    };
    let at_two = if taper < 0.2 {
        lerp(3.014, g, taper / 0.2)
    } else if taper <= 0.5 {
        g
    } else if taper <= 1.0 {
        lerp(g, 3.014, (taper - 0.5) / 0.5)
    } else {
        3.014
    };
    let h = |base: f64, bf: f64| base + (1.0 - jmax(n, bf)) * 0.445;
    let tr = taper;
    let at = [
        at_two,
        h(3.535, 0.017 + 0.996 * tr),
        h(3.942, 0.059 + 1.49 * tr - 0.552 * tr * tr),
        h(4.338, 0.21 + 1.348 * tr - 0.561 * tr * tr),
        h(4.487, 0.353 + 1.049 * tr - 0.403 * tr * tr),
    ];
    if m <= 0.25 {
        0.442
    } else if m <= 0.5 {
        lerp(0.442, 0.932, (m - 0.25) / 0.25)
    } else if m <= 1.0 {
        lerp(0.932, 1.951, (m - 0.5) / 0.5)
    } else if m <= 2.0 {
        lerp(1.951, at[0], m - 1.0)
    } else if m <= 6.0 {
        let i = jmin(libm::ceil(m) - 2.0, 4.0) as usize;
        lerp(at[i - 1], at[i], m - (i + 1) as f64)
    } else {
        at[4]
    }
}

/// Section 5.4's supersonic fin CP as a fraction of the exposed root chord (aero_3.a_3142): the charts' `f_0` and
/// `f_inf` by taper, `f_0 + (f_inf - f_0) / 2 * (beta / tan(LE))` for a subsonic leading edge and
/// `* (2 - tan(LE) / beta)` for a supersonic one.
fn fin_chart_cp(t: f64, m: f64, taper: f64) -> f64 {
    let by_taper = |rows: [(f64, f64); 5]| {
        const KNOTS: [f64; 5] = [0.0, 0.25, 0.33, 0.5, 1.0];
        let at = |i: usize| rows[i].0 * m + rows[i].1;
        if taper > 1.0 {
            return at(4);
        }
        let mut i = 1;
        while i < 4 && taper > KNOTS[i] {
            i += 1;
        }
        let (a, b) = (at(i - 1), at(i));
        a + (b - a) / (KNOTS[i] - KNOTS[i - 1]) * (taper - KNOTS[i - 1])
    };
    let f0 = by_taper([
        (0.1635, 0.0109),
        (0.2049, 0.0171),
        (0.2014, 0.0637),
        (0.2286, 0.0388),
        (0.2659, 0.1148),
    ]);
    let f_inf = by_taper([
        (0.0832, 0.3256),
        (0.1246, 0.338),
        (0.1366, 0.3588),
        (0.1651, 0.38),
        (0.2476, 0.4945),
    ]);
    let s = if t < 1.0 { 2.0 - t } else { 1.0 / t };
    f0 + (f_inf - f0) / 2.0 * s
}

/// Sections 5.3 and 5.4: one fin's supersonic (CP in the fin set's frame, CNa per reference area before the roll
/// angle's `sin^2`) at `beta`, or None for a degenerate fin.
///
/// RASAero takes the boundary layer `delta` (1 degree from the nose's end to the root's leading edge, at most ten nose
/// diameters) off the panel's root, reads the chart CNa on the exposed panel by its aspect ratio, taper and leading-edge
/// sweep, and carries it onto the body by `K_f(B) + K_B(F) = (1 + tau)^2` with `tau` on the reduced span. Its fin count
/// factor `4 F_N / N` holds for 3 to 8 fins; RASAero gives other counts no lift (its bug), where this keeps
/// `count_factor`, the fin count factor astra would use. The fin and its body carryover act at one point, the chart CP
/// on the reduced root chord, or the reduced panel's mid chord at mid span for a forward-swept fin.
pub fn supersonic_fin(
    f: &FinAero,
    beta: f64,
    delta: f64,
    count_factor: f64,
    ref_area: f64,
) -> Option<(f64, f64)> {
    let (_, root, tip) = chords(f);
    let s = f.span;
    let cos_le = f.cos_gamma_lead;
    if !(s > delta) || !(root > 0.0) || !(cos_le > 0.0) {
        return None;
    }
    let tan_abs = safe_sqrt(1.0 - pow2(cos_le)) / cos_le;
    let forward = f.mac_lead < f.root_lead;
    let x_s = if forward { -tan_abs } else { tan_abs } * s;
    // aero_1.c_1029's reduced panel.
    let lead_cut = delta * x_s / s;
    let trail_step = x_s + tip - root;
    let trail_cut = delta * trail_step / s;
    let root_red = root - lead_cut + trail_cut;
    let sweep_red = x_s - lead_cut;
    let span_red = s - delta;
    let lead_red = f.root_lead + lead_cut;
    let step_red = trail_step - trail_cut;
    let area_red = (sweep_red / 2.0 + step_red / 2.0 + (tip - step_red)) * span_red;
    if !(area_red > 0.0) || !(root_red > 0.0) {
        return None;
    }
    let aspect = pow2(2.0 * span_red) / (2.0 * area_red);
    let taper = jmin(tip / root_red, 1.0);
    let m = aspect * tan_abs;
    let tan_le = if tan_abs == 0.0 {
        libm::tan(0.01)
    } else {
        tan_abs
    };
    let t = tan_le / beta;
    let slope = fin_chart(t, beta / tan_le, m, taper) / if t <= 1.0 { beta } else { tan_le };
    let tau = f.body_radius / (f.body_radius + span_red);
    let count = modified_barrowman_fin_count(f.interference_fin_count).unwrap_or(count_factor);
    let cna = slope * area_red / ref_area * pow2(1.0 + tau) * count;
    let x = if forward {
        lead_red + sweep_red / 2.0 + area_red / span_red / 2.0
    } else {
        lead_red + fin_chart_cp(t, m, taper) * root_red
    };
    Some((x, cna))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_coefficient_tables_join_where_rasaero_joins_them() {
        // Base pressure, fin base pressure and friction compressibility are continuous across their pieces.
        for (f, at) in [
            (body_base_cp as fn(f64) -> f64, 6.0),
            (body_base_cp, 7.0),
            (fin_base_cp, 3.0),
            (fin_base_cp, 5.0),
            (friction_compressibility, 2.0),
            (friction_compressibility, 10.0),
        ] {
            let step = (f(at + 1e-9) - f(at - 1e-9)).abs();
            assert!(step < 2e-3, "{at}: {step}");
        }
        assert_eq!(body_base_cp(1.1), -0.21);
        assert_eq!(fin_base_cp(1.1), -0.46);
    }

    #[test]
    fn supersonic_base_drag_is_at_least_nasa_tr_r_100s() {
        let tube = BodyAero {
            length: 0.5,
            fore_radius: 0.05,
            aft_radius: 0.05,
            ..BodyAero::default()
        };
        let base = |mach: f64| body_base_cd(&tube, mach, 1.0, 1.0, 0.3);
        // Where RASAero's fit dips under the measurements, the measurements hold it.
        assert_eq!(base(1.95), 0.1514);
        assert_eq!(base(3.0), 0.0953);
        // Where it is above them, and outside Mach 1.3 to 4, it is RASAero's own.
        for mach in [1.3, 1.5, 3.5, 4.0, 4.5, 1.2] {
            assert_eq!(base(mach), -body_base_cp(mach), "Mach {mach}");
        }
    }

    #[test]
    fn skin_friction_is_laminar_then_transitional_and_a_rough_finish_caps_the_reynolds_number() {
        assert!(
            (skin_friction(1e5, 0.3, 1.0, 0.0, 1e4, false) - 1.328 / 1e5f64.sqrt()).abs() < 1e-15
        );
        let re = 1e7;
        let smooth = 0.455 / libm::pow(7.0, 2.58) - 1700.0 / re;
        assert!((skin_friction(re, 0.3, 1.0, 0.0, 1e4, false) - smooth).abs() < 1e-15);
        // A rough finish caps it where the roughness Reynolds number does.
        // A roughness Reynolds number above 2.58e6 caps it there.
        let rough = skin_friction(re, 0.3, 1.0, 1e-5, 1e4, false);
        let cutoff = (34.8 + 7.2 * 0.3) * libm::pow(1e5, 1.056);
        let capped = 0.455 / libm::pow(libm::log10(cutoff), 2.58) - 1700.0 / cutoff;
        assert!((rough - capped).abs() < 1e-15 && rough > smooth);
    }

    #[test]
    fn a_power_law_nose_meets_the_cone_and_the_named_fits_where_they_coincide() {
        let (l, d) = (0.3, 0.1);
        for mach in [1.2, 2.0, 4.0] {
            let cone = nose_wave_cd(SHAPE_CONICAL, 0.0, mach, l, d).unwrap();
            let power_one = nose_wave_cd(SHAPE_POWER, 1.0, mach, l, d).unwrap();
            assert!((cone - power_one).abs() < 1e-15);
            // RASAero's n = 0.5 row is its parabola's fit.
            let half = nose_wave_cd(SHAPE_POWER, 0.5, mach, l, d).unwrap();
            let parabola = nose_wave_cd(SHAPE_PARABOLIC, 1.0, mach, l, d).unwrap();
            assert!((half - parabola).abs() < 1e-15);
        }
        assert!(nose_wave_cd(SHAPE_OGIVE, 0.5, 2.0, l, d).is_none());
    }

    #[test]
    fn the_bridge_is_a_straight_line_between_the_regimes() {
        let f = |m: f64| if m < 1.0 { 1.0 } else { 3.0 };
        assert_eq!(bridge(0.9, f), 1.0);
        assert_eq!(bridge(1.05, f), 3.0);
        assert!((bridge(0.975, f) - 2.0).abs() < 1e-12);
        assert_eq!(subsonic_weight(0.5), 1.0);
        assert_eq!(subsonic_weight(1.2), 0.0);
    }

    #[test]
    fn a_boat_tail_steeper_than_rasaeros_limit_counts_as_its_limit() {
        let b = |aft: f64| BodyAero {
            length: 0.05,
            fore_radius: 0.05,
            aft_radius: aft,
            ..BodyAero::default()
        };
        let gentle = boattail_cd(&b(0.045), 2.0, 0.01);
        let theta = libm::atan(0.005 / 0.05) * 180.0 / PI;
        let want = (0.001 * theta + 0.00071 * theta * theta) / 2.0
            * (1.0 - libm::pow(0.9, 4.0))
            * PI
            * 0.0025
            / 0.01;
        assert!((gentle - want).abs() < 1e-15);
        assert_eq!(
            boattail_cd(&b(0.0), 2.0, 0.01),
            boattail_cd(&b(0.01), 2.0, 0.01)
        );
    }

    #[test]
    fn modified_barrowman_grows_a_nose_by_its_afterbody() {
        let nose = BodyAero {
            nose_shape: crate::layout::NOSE_OTHER,
            shape: SHAPE_OGIVE,
            shape_parameter: 1.0,
            length: 0.3,
            cna: 2.0,
            cp: 0.14,
            afterbody_length: 1.5,
            ..BodyAero::default()
        };
        let (x, cna) = modified_barrowman_body(&nose).unwrap();
        assert!((cna - 2.0 * libm::pow(6.0, 0.1)).abs() < 1e-15);
        assert!((x - (1.8 - (1.0 - 0.14 / 0.3) * (0.3 + 1.75 * 1.5))).abs() < 1e-15);
        let bare = BodyAero {
            afterbody_length: 0.0,
            ..nose
        };
        let (x, cna) = modified_barrowman_body(&bare).unwrap();
        assert!((x - 0.14).abs() < 1e-15 && cna == 2.0);
        // Between 182500 and 2.58e6 RASAero's middle band takes a transitional run at 2.58e6 instead.
        let middle = skin_friction(1e7, 0.3, 1.0, 1e-4, 1e4, false);
        let at = 0.455 / libm::pow(libm::log10(2.58e6), 2.58) - 1700.0 / 2.58e6;
        assert!((middle - at).abs() < 1e-15);
        assert_eq!(modified_barrowman_fin_count(4), Some(1.0));
        assert!((modified_barrowman_fin_count(3).unwrap() - 4.0 * 0.866 / 3.0).abs() < 1e-15);
    }

    #[test]
    fn the_supersonic_body_charts_join_where_their_pieces_meet() {
        // RASAero's fits are continuous to their printed digits across each break in x = beta / fineness.
        for family in [NoseFamily::Ogive, NoseFamily::Haack, NoseFamily::Cone] {
            for a in [0.0, 3.0, 10.0, 20.0] {
                for at in [
                    0.15,
                    0.5,
                    0.7,
                    0.8,
                    1.0,
                    1.0 / 0.7,
                    1.0 / 0.45,
                    2.0,
                    1.0 / 0.35,
                    4.0,
                ] {
                    let (lo, hi) = (at - 1e-9, at + 1e-9);
                    let dk = nose_chart_cna(family, lo, a) - nose_chart_cna(family, hi, a);
                    let df = nose_chart_cp(family, lo, a) - nose_chart_cp(family, hi, a);
                    assert!(dk.abs() < 6e-3, "CNa {at} {a}: {dk}");
                    assert!(df.abs() < 6e-3, "CP {at} {a}: {df}");
                }
            }
        }
        // A boat tail reaches the slender-body -2 where the cubic ends.
        let tail = BodyAero {
            length: 2.1491 * 0.2,
            fore_radius: 0.1,
            aft_radius: 0.0,
            ..BodyAero::default()
        };
        let (x, cna) = supersonic_body(&tail, 1.0 - 1e-9).unwrap();
        assert!((cna + 2.0 * PI * 0.01).abs() < 1e-4 && (x - 0.55 * tail.length).abs() < 1e-15);
        // A power law at n = 1 is the cone it is.
        let cone = BodyAero {
            nose_shape: crate::layout::NOSE_OTHER,
            shape: SHAPE_CONICAL,
            length: 0.4,
            aft_radius: 0.05,
            afterbody_length: 1.0,
            ..BodyAero::default()
        };
        let power = BodyAero {
            shape: SHAPE_POWER,
            shape_parameter: 1.0,
            ..cone
        };
        assert_eq!(supersonic_body(&cone, 1.5), supersonic_body(&power, 1.5));
    }

    fn panel(root: f64, tip: f64, span: f64, sweep: f64) -> FinAero {
        let cos = span / libm::sqrt(span * span + sweep * sweep);
        let area = (root + tip) / 2.0 * span;
        FinAero {
            interference_fin_count: 4,
            fin_area: area,
            span,
            cos_gamma_lead: cos,
            root_lead: 0.0,
            root_trail: root,
            mac_lead: sweep * (root + 2.0 * tip) / (3.0 * (root + tip)),
            body_radius: 0.05,
            ..FinAero::default()
        }
    }

    #[test]
    fn a_supersonic_rectangular_fin_is_ackerets_on_the_exposed_panel() {
        // Four unswept fins with no boundary layer: 4.025 / beta per panel, (1 + tau)^2 carryover, CP near mid chord.
        let f = panel(0.1, 0.1, 0.1, 0.0);
        let beta = 2.0;
        let (x, cna) = supersonic_fin(&f, beta, 0.0, 1.0, 0.01).unwrap();
        let t = libm::tan(0.01) / beta;
        let slope = 4.025 - 10.145 * t + 9.709 * t * t - 3.147 * t * t * t;
        let want = slope / beta * 0.01 / 0.01 * pow2(1.0 + 0.05 / 0.15);
        assert!((cna - want).abs() < 1e-12, "{cna} {want}");
        let f_at = 0.1148 + (0.4945 - 0.1148) / 2.0 * (2.0 - t);
        assert!((x - f_at * 0.1).abs() < 1e-15, "{x}");
        // The boundary layer shortens the span and moves nothing else on an unswept panel.
        let (_, thinner) = supersonic_fin(&f, beta, 0.01, 1.0, 0.01).unwrap();
        assert!(thinner < cna);
        // Two fins keep the count factor astra gives them, where RASAero gives them no lift.
        let two = FinAero {
            interference_fin_count: 2,
            ..f
        };
        assert_eq!(supersonic_fin(&two, beta, 0.0, 1.0, 0.01), Some((x, cna)));
    }

    #[test]
    fn the_supersonic_fin_chart_is_continuous_where_the_leading_edge_goes_sonic() {
        // At tan(LE) = beta the supersonic-edge cubics and the subsonic-edge table meet to the charts' reading.
        for m in [0.2, 0.4, 0.8, 1.5, 2.5, 3.5, 4.5, 5.5, 7.0] {
            for taper in [0.0, 0.3, 0.7, 1.0] {
                let lo = fin_chart(1.0 - 1e-9, 1.0, m, taper);
                let hi = fin_chart(1.0 + 1e-9, 1.0, m, taper);
                assert!(
                    (lo - hi).abs() < 0.06 * lo,
                    "m {m} taper {taper}: {lo} {hi}"
                );
                let (lo, hi) = (
                    fin_chart_cp(1.0 - 1e-9, m, taper),
                    fin_chart_cp(1.0 + 1e-9, m, taper),
                );
                assert!((lo - hi).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn the_modified_barrowman_fin_is_rasaeros_formula() {
        // A swept trapezoid: Q from the mid-chord line, (1 + tau)^2, K_T(B) at the quarter MAC, K_B(T) at c_r / 4.
        let (root, tip, span, sweep) = (0.2, 0.1, 0.1, 0.1);
        let l_m = libm::sqrt(pow2(sweep + tip / 2.0 - root / 2.0) + span * span);
        let f = FinAero {
            cos_gamma: span / l_m,
            ..panel(root, tip, span, sweep)
        };
        let (x, cna) = modified_barrowman_fin(&f, 1.0, 0.01).unwrap();
        let q = 1.0 + libm::sqrt(1.0 + pow2(2.0 * l_m / (root + tip)));
        let tau = 0.05 / 0.15;
        let k_fin = 1.0 + 0.803 * tau + 0.201 * tau * tau;
        let k_body = pow2(1.0 + tau) - k_fin;
        // Per fin before sin^2, so four fins at 90 degrees apart sum to twice this: RASAero's 16 (s/d)^2 / Q on pi d^2 / 4.
        let want = 2.0 * PI * span * span / q / 0.01 * pow2(1.0 + tau);
        assert!((cna - want).abs() < 1e-12 * want, "{cna} {want}");
        let x_fin = sweep * (root + 2.0 * tip) / (3.0 * (root + tip))
            + (root + tip - root * tip / (root + tip)) / 6.0;
        let want_x = (k_fin * x_fin + k_body * root / 4.0) / (k_fin + k_body);
        assert!((x - want_x).abs() < 1e-12, "{x} {want_x}");
        // Two fins keep astra's count factor, where RASAero's F_N = 1 counts them as four.
        let two = FinAero {
            interference_fin_count: 2,
            ..f
        };
        assert_eq!(modified_barrowman_fin(&two, 1.0, 0.01), Some((x, cna)));
    }

    #[test]
    fn a_blunt_tip_adds_half_the_stagnation_pressure_on_its_area() {
        assert_eq!(tip_bluntness_cd(2.0, 0.0, 0.05), 0.0);
        let cd = tip_bluntness_cd(2.0, 0.01, 0.05);
        assert!((cd - cp_max(2.0) / 2.0 * 0.04).abs() < 1e-15);
    }

    #[test]
    fn a_fully_turbulent_design_takes_rasaeros_turbulent_friction() {
        let rounded = FinAero {
            cross_section: CROSS_ROUNDED,
            thickness: 0.003,
            ..panel(0.1, 0.05, 0.08, 0.05)
        };
        // Subsonic, at a fin Reynolds number under 5e5: the rounded fit takes 2.7 only where the design asks for it.
        let (re, length) = (1e6, 1.0);
        let laminar = fin_friction_cd(&rounded, 0.3, re, length, 0.0, 0.01, false);
        let turbulent = fin_friction_cd(&rounded, 0.3, re, length, 0.0, 0.01, true);
        assert!(
            (turbulent / laminar - 2.7).abs() < 1e-12,
            "{laminar} {turbulent}"
        );
        // A section with no fit runs on the fully turbulent coefficient, more than the laminar one.
        let thin = FinAero {
            cross_section: CROSS_AIRFOIL,
            airfoil: AIRFOIL_DOUBLEWEDGE,
            ..rounded
        };
        assert!(
            fin_friction_cd(&thin, 0.3, re, length, 0.0, 0.01, true)
                > fin_friction_cd(&thin, 0.3, re, length, 0.0, 0.01, false)
        );
        // A square fin is turbulent on either side of the bridge, with or without the design's flag.
        let square = FinAero {
            cross_section: CROSS_SQUARE,
            ..rounded
        };
        let sub = |turbulent| fin_friction_cd(&square, 0.3, re, length, 0.0, 0.01, turbulent);
        assert_eq!(sub(false), sub(true));
        let sup = |turbulent| fin_friction_cd(&square, 1.5, re, length, 0.0, 0.01, turbulent);
        assert_eq!(sup(false), sup(true));
    }
}
