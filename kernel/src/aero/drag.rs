//! BarrowmanDragCalculator's Mach and Reynolds terms, with RASAeroDragCalculator's replacements behind the
//! supersonic flag: skin friction, roughness, stagnation and base pressure, and the axial share of the drag.
use super::interp::{Poly, eval};
use super::math::{clamp, jmax, jmin, pow2, safe_sqrt};
use crate::layout::BodyAero;
use core::f64::consts::PI;

/// calculateFrictionCoefficient: the skin-friction coefficient at a Reynolds number, smooth or rough finish.
pub fn friction_coefficient(perfect_finish: bool, mach: f64, re: f64, van_driest: bool) -> f64 {
    let mut cf;
    let mut c1 = 1.0;
    let mut c2 = 1.0;
    if perfect_finish {
        if re < 1.0e4 {
            cf = 1.33e-2;
        } else if re < 5.39e5 {
            cf = 1.328 / safe_sqrt(re);
        } else {
            cf = 1.0 / pow2(1.50 * libm::log(re) - 5.6) - 1700.0 / re;
        }
        if mach < 1.1 && re > 1.0e6 {
            if re < 3.0e6 {
                c1 = 1.0 - 0.1 * pow2(mach) * (re - 1.0e6) / 2.0e6;
            } else {
                c1 = 1.0 - 0.1 * pow2(mach);
            }
        }
        if mach > 0.9 && re > 1.0e6 {
            if re < 3.0e6 {
                c2 = 1.0
                    + (1.0 / libm::pow(1.0 + 0.045 * pow2(mach), 0.25) - 1.0) * (re - 1.0e6)
                        / 2.0e6;
            } else {
                c2 = 1.0 / libm::pow(1.0 + 0.045 * pow2(mach), 0.25);
            }
        }
        if mach < 0.9 {
            cf *= c1;
        } else if mach < 1.1 {
            cf *= c2 * (mach - 0.9) / 0.2 + c1 * (1.1 - mach) / 0.2;
        } else {
            cf *= c2;
        }
    } else {
        if re < 1.0e4 {
            cf = 1.48e-2;
        } else {
            cf = 1.0 / pow2(1.50 * libm::log(re) - 5.6);
        }
        if mach < 1.1 {
            c1 = 1.0 - 0.1 * pow2(mach);
        }
        if mach > 0.9 {
            c2 = turbulent_compressibility(mach, van_driest);
        }
        if mach < 0.9 {
            cf *= c1;
        } else if mach < 1.1 {
            cf *= c2 * (mach - 0.9) / 0.2 + c1 * (1.1 - mach) / 0.2;
        } else {
            cf *= c2;
        }
    }
    cf
}

/// turbulentCompressibility; replaced (Term::FrictionCompressibility), it fades into Van Driest II from Mach 3.5
/// to 4.5.
pub fn turbulent_compressibility(mach: f64, van_driest: bool) -> f64 {
    let mut c2 = 1.0 / libm::pow(1.0 + 0.15 * pow2(mach), 0.58);
    if van_driest && mach > 3.5 {
        let c_vd = 1.0 / libm::pow(1.0 + 0.144 * pow2(mach), 0.65);
        let t = clamp((mach - 3.5) / 1.0, 0.0, 1.0);
        c2 = c2 * (1.0 - t) + c_vd * t;
    }
    c2
}

/// calculateRoughnessCorrection.
pub fn roughness_correction(mach: f64) -> f64 {
    if mach < 0.9 {
        1.0 - 0.1 * pow2(mach)
    } else if mach > 1.1 {
        1.0 / (1.0 + 0.18 * pow2(mach))
    } else {
        let c1 = 1.0 - 0.1 * pow2(0.9);
        let c2 = 1.0 / (1.0 + 0.18 * pow2(1.1));
        c2 * (mach - 0.9) / 0.2 + c1 * (1.1 - mach) / 0.2
    }
}

/// calculateStagnationCD.
pub fn stagnation_cd(m: f64) -> f64 {
    let pressure = if m <= 1.0 {
        1.0 + pow2(m) / 4.0 + pow2(pow2(m)) / 40.0
    } else {
        1.84 - 0.76 / pow2(m) + 0.166 / pow2(pow2(m)) + 0.035 / pow2(m * m * m)
    };
    0.85 * pressure
}

/// calculateBaseCD.
pub fn base_cd(m: f64) -> f64 {
    if m <= 1.0 {
        return 0.12 + 0.13 * m * m;
    }
    0.25 / m
}

/// NASA TR R-100 Fig. 3: the 3-D base-pressure magnitude with turbulent flow ahead of the base, by Mach.
const R100_MACH: [f64; 12] = [
    1.30, 1.50, 1.70, 1.95, 2.00, 2.30, 2.36, 2.55, 3.00, 3.50, 3.90, 4.00,
];
const R100_BASE_CD: [f64; 12] = [
    0.189, 0.178, 0.165, 0.1514, 0.1475, 0.1287, 0.1255, 0.1153, 0.0953, 0.0779, 0.0662, 0.0638,
];

/// effectiveBaseCD; replaced (Term::BaseDragCap), it is capped at 1.2/M² above Mach 1; replaced
/// (Term::BaseDragFloor), from Mach 1.3 to 4.0 inclusive it is at least R-100's value, linearly interpolated. The
/// table ends at Mach 4.00 above the 0.25/M branch there, so the coefficient steps down 2 % just above it.
pub fn effective_base_cd(mach: f64, capped: bool, floored: bool) -> f64 {
    let mut cd = base_cd(mach);
    if capped && mach > 1.0 {
        cd = jmin(cd, 1.2 / (mach * mach));
    }
    if floored && let Some(r100) = r100_base_cd(mach) {
        cd = jmax(cd, r100);
    }
    cd
}

/// NASA TR R-100's measured base drag from Mach 1.3 to 4.0 inclusive, linearly interpolated; None outside it.
pub fn r100_base_cd(mach: f64) -> Option<f64> {
    if !(1.3..=4.0).contains(&mach) {
        return None;
    }
    let mut upper = 1;
    while upper < R100_MACH.len() - 1 && mach > R100_MACH[upper] {
        upper += 1;
    }
    let lower = upper - 1;
    let fraction = (mach - R100_MACH[lower]) / (R100_MACH[upper] - R100_MACH[lower]);
    Some(R100_BASE_CD[lower] + fraction * (R100_BASE_CD[upper] - R100_BASE_CD[lower]))
}

/// Where the measured subsonic body-base level rejoins 0.25/M, and where the boat-tail cube law starts.
const BODY_BASE_JOIN_MACH: f64 = 1.05;
const BODY_BASE_LEVEL: f64 = 0.136;
const BOAT_TAIL_FULL_MACH: f64 = 1.2;
/// Math.toDegrees as java.lang.Math defines it.
const RADIANS_TO_DEGREES: f64 = 57.29577951308232;
/// The steepest boat tail the cube law reaches, with a tolerance for rounded inch and metric dimensions.
const BOAT_TAIL_MAX_DEG: f64 = 16.0 + 1e-3;

/// bodyBaseCD: an exposed body base's coefficient from the shared one. Replaced (Term::BodyBaseLevel), below Mach 1.05
/// it is at most the level of NACA and NASA base measurements: 0.136 to Mach 0.9, then linear to 0.25/1.05. Replaced
/// (Term::BoatTailBase), above Mach 1.05 the base behind a part narrowing at a chord angle of 16° or less scales by
/// its aft over fore radius, the cube law of NSWC TR 81-156 eq. 18, blended in to Mach 1.2.
pub fn body_base_cd(base: f64, mach: f64, b: &BodyAero, level: bool, boat_tail: bool) -> f64 {
    if mach < BODY_BASE_JOIN_MACH {
        if !level {
            return base;
        }
        let measured = if mach <= 0.9 {
            BODY_BASE_LEVEL
        } else {
            BODY_BASE_LEVEL + (0.25 / 1.05 - BODY_BASE_LEVEL) * (mach - 0.9) / 0.15
        };
        return jmin(base, measured);
    }
    let (fore, aft) = (b.fore_radius, b.aft_radius);
    // A zero-length part is a disk, with no taper.
    if !boat_tail
        || !(mach > BODY_BASE_JOIN_MACH)
        || b.length == 0.0
        || !(aft < fore)
        || libm::atan2(fore - aft, b.length) * RADIANS_TO_DEGREES > BOAT_TAIL_MAX_DEG
    {
        return base;
    }
    let w = jmin(
        1.0,
        (mach - BODY_BASE_JOIN_MACH) / (BOAT_TAIL_FULL_MACH - BODY_BASE_JOIN_MACH),
    );
    base * (1.0 + w * (aft / fore - 1.0))
}

/// BarrowmanDragCalculator's axialDragPoly1 and axialDragPoly2: the axial share of the drag below and above 17°.
fn axial_polys() -> &'static (Vec<f64>, Vec<f64>) {
    static POLYS: std::sync::OnceLock<(Vec<f64>, Vec<f64>)> = std::sync::OnceLock::new();
    POLYS.get_or_init(|| {
        let a17 = 17.0 * PI / 180.0;
        let p1 = Poly::new(&[&[0.0, a17], &[0.0, a17]]).interpolator(&[1.0, 1.3, 0.0, 0.0]);
        let p2 = Poly::new(&[&[a17, PI / 2.0], &[a17, PI / 2.0], &[PI / 2.0]])
            .interpolator(&[1.3, 0.0, 0.0, 0.0, 0.0]);
        (p1, p2)
    })
}

/// LookupTableDragCalculator.toAxialDrag: calculateAxialCD's polynomials, but the sign is taken from the clamped
/// angle, so at exactly 90° the axial drag keeps its sign.
pub fn lookup_axial_cd(aoa_in: f64, cd: f64) -> f64 {
    let mut aoa = clamp(aoa_in, 0.0, PI);
    let positive = aoa <= PI / 2.0;
    if !positive {
        aoa = PI - aoa;
    }
    let (p1, p2) = axial_polys();
    let mul = if aoa < 17.0 * PI / 180.0 {
        eval(aoa, p1)
    } else {
        eval(aoa, p2)
    };
    let axial = mul * cd;
    if positive { axial } else { -axial }
}

/// calculateAxialCD: the drag coefficient along the rocket's axis at an angle of attack (rad), negative past 90°.
pub fn axial_cd(aoa_in: f64, cd: f64) -> f64 {
    let mut aoa = clamp(aoa_in, 0.0, PI);
    if aoa > PI / 2.0 {
        aoa = PI - aoa;
    }
    let (p1, p2) = axial_polys();
    let mul = if aoa < 17.0 * PI / 180.0 {
        eval(aoa, p1)
    } else {
        eval(aoa, p2)
    };
    if aoa_in < PI / 2.0 {
        mul * cd
    } else {
        -mul * cd
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axial_drag_is_the_drag_head_on_and_turns_over_past_ninety_degrees() {
        assert_eq!(axial_cd(0.0, 0.5), 0.5);
        let at17 = axial_cd(17.0 * PI / 180.0, 1.0);
        assert!((at17 - 1.3).abs() < 1e-12, "{at17}");
        assert!(axial_cd(PI / 2.0, 1.0).abs() < 1e-12);
        assert!(axial_cd(PI - 0.1, 1.0) < 0.0);
        assert!((axial_cd(PI - 0.1, 1.0) + axial_cd(0.1, 1.0)).abs() < 1e-12);
    }

    #[test]
    fn rough_friction_follows_the_turbulent_fit() {
        let cf = friction_coefficient(false, 0.3, 1.0e6, false);
        assert_eq!(
            cf,
            1.0 / pow2(1.50 * libm::log(1.0e6) - 5.6) * (1.0 - 0.1 * 0.09)
        );
        assert_eq!(
            friction_coefficient(false, 0.3, 5.0e3, false),
            1.48e-2 * (1.0 - 0.1 * 0.09)
        );
    }

    #[test]
    fn smooth_friction_is_laminar_at_low_reynolds_numbers() {
        assert_eq!(
            friction_coefficient(true, 0.1, 1.0e5, false),
            1.328 / f64::sqrt(1.0e5)
        );
    }

    #[test]
    fn a_body_base_takes_the_measured_level_and_a_gentle_boat_tail_the_cube_law() {
        let tail = |length: f64| BodyAero {
            fore_radius: 0.05,
            aft_radius: 0.04,
            length,
            ..BodyAero::default()
        };
        let cd = |mach: f64, b: &BodyAero, level: bool, boat_tail: bool| {
            body_base_cd(base_cd(mach), mach, b, level, boat_tail)
        };
        let gentle = tail(0.1);
        // Off, the shared coefficient everywhere.
        for mach in [0.3, 0.9, 1.0, 1.05, 1.2, 3.0] {
            assert_eq!(cd(mach, &gentle, false, false), base_cd(mach));
        }
        // The level: OpenRocket's own where that is lower, 0.136 to Mach 0.9, rejoining at Mach 1.05.
        assert_eq!(cd(0.3, &gentle, true, true), base_cd(0.3));
        assert_eq!(cd(0.9, &gentle, true, true), 0.136);
        assert!((cd(1.05 - 1e-12, &gentle, true, true) - 0.25 / 1.05).abs() < 1e-9);
        // The cube law: whole from Mach 1.2, half way at Mach 1.125, only within 16 degrees, never a disk.
        assert_eq!(cd(1.05, &gentle, true, true), base_cd(1.05));
        assert!((cd(1.125, &gentle, true, true) / base_cd(1.125) - 0.9).abs() < 1e-12);
        assert!((cd(2.0, &gentle, true, true) / base_cd(2.0) - 0.8).abs() < 1e-12);
        assert_eq!(cd(2.0, &gentle, true, false), base_cd(2.0));
        let at = |deg: f64| tail(0.01 / libm::tan(deg * PI / 180.0));
        assert!(cd(2.0, &at(16.0), true, true) < base_cd(2.0));
        assert_eq!(cd(2.0, &at(16.1), true, true), base_cd(2.0));
        assert_eq!(cd(2.0, &tail(0.0), true, true), base_cd(2.0));
    }

    #[test]
    fn the_supersonic_model_fades_only_above_mach_three_and_a_half() {
        assert_eq!(
            turbulent_compressibility(3.0, true),
            turbulent_compressibility(3.0, false)
        );
        assert!(turbulent_compressibility(5.0, true) != turbulent_compressibility(5.0, false));
        assert_eq!(effective_base_cd(0.5, true, true), base_cd(0.5));
        assert_eq!(
            effective_base_cd(3.0, true, false),
            (0.25f64 / 3.0).min(1.2 / 9.0)
        );
        // The R-100 floor: its table points, interpolated between them, and the original law outside Mach 1.3-4.0.
        let near = |a: f64, b: f64| (a - b).abs() < 1e-15;
        assert!(near(effective_base_cd(3.0, true, true), 0.0953));
        assert_eq!(effective_base_cd(1.3, false, true), 0.25 / 1.3);
        assert!(near(effective_base_cd(1.4, false, true), 0.1835));
        assert!(near(effective_base_cd(4.0, true, true), 0.0638));
        assert_eq!(
            effective_base_cd(4.0 + 1e-9, true, true),
            effective_base_cd(4.0 + 1e-9, true, false)
        );
        assert_eq!(
            effective_base_cd(1.2, true, true),
            effective_base_cd(1.2, true, false)
        );
    }

    #[test]
    fn base_and_roughness_are_continuous_at_their_joins() {
        assert!((base_cd(1.0) - base_cd(1.0 + 1e-12)).abs() < 1e-9);
        assert!((roughness_correction(0.9) - roughness_correction(0.9 - 1e-12)).abs() < 1e-9);
    }
}
