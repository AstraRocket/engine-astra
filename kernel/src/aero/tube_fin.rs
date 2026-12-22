//! TubeFinSetCalc and its TubeCalc: one tube's Ribner CNa, CP and roll, the pipe-flow pressure drag through a tube
//! (shared with launch lugs, LaunchLugCalc), and rail buttons (RailButtonCalc).
use super::Forces;
use super::conditions::Conditions;
use super::cp_pos::cp_pos;
use super::fin::stall_angle;
use super::math::{EPSILON, clamp, equals, jmin, mmin, pow2};
use crate::layout::{ButtonAero, TubeFinAero};

/// One tube's CP (x in the set's frame, weight CNa), CN and roll.
pub fn tube_fin_forces(t: &TubeFinAero, c: &Conditions) -> Forces {
    if t.outer_radius < 0.001 {
        return Forces::default();
    }
    let cna = t.cna / c.ref_area;
    let x = cp_pos(c.mach, c.beta, t.aspect_ratio) * t.chord;
    // The cant angle is always 0 for tube fins.
    let cant_angle = 0.0;
    let mut roll_force = (t.body_radius + t.outer_radius) * cna * cant_angle / c.ref_length;
    let stall = stall_angle();
    if c.aoa > stall {
        roll_force *= clamp(1.0 - (c.aoa - stall) / (stall / 2.0), 0.0, 1.0);
    }
    let velocity = c.velocity();
    let roll_damp = if velocity < EPSILON {
        0.0
    } else {
        (t.body_radius + t.outer_radius) * c.roll_rate / velocity * cna / c.ref_length
    };
    let cn = cna * mmin(c.aoa, stall);
    Forces {
        cp_x: x,
        cp_w: cna,
        cn,
        roll_force,
        roll_damp,
    }
}

/// What TubeCalc reads of a tube: its length, bore and frontal ring, and the finish roughness.
#[derive(Clone, Copy, Debug)]
pub struct Tube {
    pub length: f64,
    /// 2 x the inner radius.
    pub diameter: f64,
    pub inner_area: f64,
    pub frontal_area: f64,
    /// m: the finish roughness, for the pipe friction factor.
    pub epsilon: f64,
}

/// TubeCalc.calculatePressureCD: pipe-flow loss through the bore plus the frontal ring.
pub fn tube_pressure_cd(t: &Tube, c: &Conditions, stagnation: f64, base: f64) -> f64 {
    let v = c.velocity();
    if v < EPSILON {
        return 0.0;
    }
    let mut tube_cd = 0.0;
    if t.inner_area > EPSILON {
        let re = v * t.diameter / c.atmosphere.kinematic_viscosity();
        if re > 0.0 {
            // Swamee-Jain, its argument held below 1 so the logarithm cannot reach 0 at a very low Reynolds number.
            let arg = jmin(
                t.epsilon / (3.7 * t.diameter) + 5.74 / libm::pow(re, 0.9),
                0.5,
            );
            let f = 0.25 / pow2(libm::log10(arg));
            tube_cd = f * t.length / t.diameter;
        }
    }
    (tube_cd * t.inner_area + 0.7 * (stagnation + base) * t.frontal_area) / c.ref_area
}

/// TubeFinSetCalc.calculateFrictionCD.
pub fn tube_fin_friction_cd(t: &TubeFinAero, component_cf: f64, ref_area: f64) -> f64 {
    component_cf * t.wetted_area / ref_area
}

/// TubeFinSetCalc.calculatePressureCD: the tube's own, plus the interstice against the body.
pub fn tube_fin_pressure_cd(
    t: &TubeFinAero,
    roughness: f64,
    c: &Conditions,
    stagnation: f64,
    base: f64,
) -> f64 {
    let tube = Tube {
        length: t.chord,
        diameter: t.inner_diameter,
        inner_area: t.inner_area,
        frontal_area: t.frontal_area,
        epsilon: roughness,
    };
    tube_pressure_cd(&tube, c, stagnation, base)
        + (stagnation + base) * t.interstice_area / c.ref_area
}

/// RailButtonCalc's Gowen and Perkins cylinder drag against Mach.
const CD_DOMAIN: [f64; 12] = [0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 1.0, 1.6, 2.0, 2.8, 100.0];
const CD_RANGE: [f64; 12] = [
    1.2, 1.22, 1.25, 1.3, 1.4, 1.5, 1.6, 2.1, 1.5, 1.45, 1.33, 1.33,
];

/// MathUtil.map.
fn map(value: f64, from_min: f64, from_max: f64, to_min: f64, to_max: f64) -> f64 {
    if equals(to_min, to_max) {
        return to_min;
    }
    (value - from_min) / (from_max - from_min) * (to_max - to_min) + to_min
}

/// MathUtil.interpolate(domain, range, t).
fn interpolate_list(domain: &[f64], range: &[f64], t: f64) -> f64 {
    let length = domain.len();
    if length <= 1 || t < domain[0] || t > domain[length - 1] + EPSILON {
        return f64::NAN;
    }
    let mut right = 1;
    while t > domain[right] + EPSILON {
        right += 1;
    }
    let left = right - 1;
    let deltax = domain[right] - domain[left];
    let deltay = range[right] - range[left];
    if deltax.abs() < EPSILON {
        if deltay < -EPSILON {
            return f64::NEG_INFINITY;
        } else if deltay > EPSILON {
            return f64::INFINITY;
        }
        return 0.0;
    }
    range[left] + (t - domain[left]) * deltay / deltax
}

/// RailButtonCalc.calculatePressureCD: each button in the boundary layer at its station, averaged over the buttons.
/// RASAero II's rail guide drag coefficient on the guide's diameter times height (aero_3.b_3458), with its transonic
/// gap, Mach 0.9 to 1.05, bridged by a straight line as RASAero bridges its totals.
pub fn rasaero_rail_guide_cd(mach: f64) -> f64 {
    fn sub(m: f64) -> f64 {
        if m <= 0.7 {
            4.5 * 1.12 / libm::sqrt(1.0 - m * m)
        } else if m <= 0.8 {
            4.5 * (1.57 - 0.7 * (m - 0.7))
        } else {
            4.5 * (1.5 + 6.0 * (m - 0.8))
        }
    }
    fn sup(m: f64) -> f64 {
        if m <= 1.8 {
            4.5 * (4.715 - 3.7 * m + 0.986 * m * m)
        } else {
            5.625
        }
    }
    if mach <= 0.9 {
        sub(mach)
    } else if mach >= 1.05 {
        sup(mach)
    } else {
        let t = (mach - 0.9) / 0.15;
        (1.0 - t) * sub(0.9) + t * sup(1.05)
    }
}

/// A rail button's pressure drag on the rasaeroA model (`Term::ButtonPressure`): the set is one RASAero rail guide of the
/// buttons' diameter and height, its drag shared by the buttons, since RASAero's one rail guide entry stands for the
/// rocket's guides together.
pub fn rasaero_button_pressure_cd(b: &ButtonAero, c: &Conditions) -> f64 {
    if b.instance_count == 0 || b.total_height < EPSILON {
        return 0.0;
    }
    rasaero_rail_guide_cd(c.mach) * b.outer_diameter * b.total_height
        / c.ref_area
        / b.instance_count as f64
}

pub fn button_pressure_cd(
    b: &ButtonAero,
    positions: &[f64],
    c: &Conditions,
    stagnation: f64,
) -> f64 {
    let button_ht = b.total_height;
    let outer_area = button_ht * b.outer_diameter;
    let notch_area = (b.outer_diameter - b.inner_diameter) * b.inner_height;
    let ref_area = outer_area - notch_area;
    if b.instance_count == 0 || button_ht < EPSILON || ref_area < EPSILON {
        return 0.0;
    }
    let mut cd_mul = 0.0;
    if c.mach > EPSILON {
        for &x in positions.iter().take(b.instance_count as usize) {
            let mut del = 0.0;
            if x > 0.0 {
                let rex = c.velocity() * x / c.atmosphere.kinematic_viscosity();
                if rex > 0.0 {
                    del = 0.37 * x / libm::pow(rex, 0.2);
                }
            }
            let mach = if button_ht > del {
                (button_ht - 0.5 * del) * c.mach / button_ht
            } else {
                map(button_ht / 2.0, 0.0, del, 0.0, c.mach)
            };
            let mut cd = interpolate_list(&CD_DOMAIN, &CD_RANGE, mach);
            cd = cd * pow2(mach) / pow2(c.mach);
            cd_mul += cd;
        }
        cd_mul /= b.instance_count as f64;
    } else {
        cd_mul = 8.786395072609939E-4;
    }
    cd_mul * stagnation * ref_area / c.ref_area
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quarter_chord_subsonic_and_nothing_for_a_vanishing_tube() {
        let t = TubeFinAero {
            outer_radius: 0.01,
            chord: 0.08,
            aspect_ratio: 0.2,
            cna: 0.003,
            ..TubeFinAero::default()
        };
        let c = Conditions::new(0.05, 0.002);
        let f = tube_fin_forces(&t, &c);
        assert_eq!((f.cp_x, f.cp_w, f.cn), (0.02, 0.003 / 0.002, 0.0));
        let gone = TubeFinAero {
            outer_radius: 0.0005,
            ..t
        };
        assert_eq!(tube_fin_forces(&gone, &c), Forces::default());
    }

    #[test]
    fn a_bore_adds_pipe_loss_to_the_frontal_ring() {
        let c = Conditions::new(0.05, 0.002);
        let ring = Tube {
            length: 0.05,
            diameter: 0.0,
            inner_area: 0.0,
            frontal_area: 1e-5,
            epsilon: 60e-6,
        };
        let ring_only = tube_pressure_cd(&ring, &c, 1.0, 0.12);
        assert_eq!(ring_only, 0.7 * 1.12 * 1e-5 / 0.002);
        let bore = Tube {
            diameter: 0.005,
            inner_area: 2e-5,
            ..ring
        };
        let bored = tube_pressure_cd(&bore, &c, 1.0, 0.12);
        assert!(bored > ring_only);
    }

    #[test]
    fn buttons_in_the_boundary_layer_drag_less() {
        let b = ButtonAero {
            instance_count: 2,
            total_height: 0.01,
            outer_diameter: 0.01,
            inner_diameter: 0.006,
            inner_height: 0.004,
            ..ButtonAero::default()
        };
        let mut c = Conditions::new(0.05, 0.002);
        c.set_mach(0.5);
        let fore = button_pressure_cd(&b, &[0.1, 0.2], &c, 1.0);
        let aft = button_pressure_cd(&b, &[1.0, 1.5], &c, 1.0);
        assert!(fore > aft && aft > 0.0);
        c.set_mach(0.0);
        let area = 0.01 * 0.01 - (0.01 - 0.006) * 0.004;
        assert_eq!(
            button_pressure_cd(&b, &[0.1, 0.2], &c, 1.0),
            8.786395072609939E-4 * 1.0 * area / 0.002
        );
        assert!(interpolate_list(&CD_DOMAIN, &CD_RANGE, 200.0).is_nan());
    }

    #[test]
    fn the_rasaero_rail_guide_is_one_guide_shared_by_the_buttons() {
        // RASAero II's figures: 5.04 at rest, 6.75 at Mach 0.8, 5.625 past Mach 1.8.
        assert!((rasaero_rail_guide_cd(0.0) - 5.04).abs() < 1e-12);
        assert!((rasaero_rail_guide_cd(0.8) - 6.75).abs() < 1e-12);
        assert_eq!(rasaero_rail_guide_cd(3.0), 5.625);
        // Continuous where RASAero's own pieces meet, and across the bridged transonic gap.
        for m in [0.7, 0.8, 0.9, 1.05, 1.8] {
            let step = (rasaero_rail_guide_cd(m + 1e-9) - rasaero_rail_guide_cd(m - 1e-9)).abs();
            assert!(step < 0.05, "{m}: {step}");
        }
        let b = ButtonAero {
            instance_count: 2,
            total_height: 0.01,
            outer_diameter: 0.008,
            ..ButtonAero::default()
        };
        let mut c = Conditions::new(0.05, 0.002);
        c.set_mach(2.0);
        let each = rasaero_button_pressure_cd(&b, &c);
        assert!((2.0 * each - 5.625 * 0.008 * 0.01 / 0.002).abs() < 1e-15);
        let none = ButtonAero {
            instance_count: 0,
            ..b
        };
        assert_eq!(rasaero_button_pressure_cd(&none, &c), 0.0);
    }

    #[test]
    fn a_tube_fin_at_zero_airspeed_has_no_roll_damping() {
        let t = TubeFinAero {
            outer_radius: 0.012,
            body_radius: 0.012,
            chord: 0.05,
            aspect_ratio: 0.48,
            cna: 0.003,
            ..TubeFinAero::default()
        };
        let mut c = Conditions::new(0.024, 0.00045);
        c.set_mach(0.0);
        for rate in [0.0, 10.0, -10.0] {
            c.set_roll_rate(rate);
            assert_eq!(tube_fin_forces(&t, &c).roll_damp, 0.0, "{rate}");
        }
        c.set_mach(0.1);
        assert!(tube_fin_forces(&t, &c).roll_damp < 0.0);
    }

    #[test]
    fn a_bore_stays_finite_where_the_friction_formula_has_its_pole() {
        let mut c = Conditions::new(0.05, 0.002);
        let bore = Tube {
            length: 0.05,
            diameter: 0.005,
            inner_area: 2e-5,
            frontal_area: 1e-5,
            epsilon: 60e-6,
        };
        // The Reynolds number where the formula's argument is 1, and its logarithm 0.
        let relative = bore.epsilon / (3.7 * bore.diameter);
        let pole = libm::pow(5.74 / (1.0 - relative), 1.0 / 0.9);
        let at_pole =
            pole * c.atmosphere.kinematic_viscosity() / bore.diameter / c.atmosphere.mach_speed();
        let largest = 0.25 / pow2(libm::log10(0.5)) * bore.length / bore.diameter;
        let ring = 0.7 * 1.12 * bore.frontal_area;
        for share in [0.01, 0.5, 0.99, 1.0, 1.01, 2.0] {
            c.set_mach(at_pole * share);
            assert!(c.mach > 0.0);
            let cd = tube_pressure_cd(&bore, &c, 1.0, 0.12);
            let limit = (largest * bore.inner_area + ring) / c.ref_area;
            assert!(cd > 0.0 && cd <= limit * (1.0 + 1e-12), "{share}: {cd}");
        }
    }

    #[test]
    fn a_button_at_or_ahead_of_the_nose_tip_meets_the_free_stream() {
        let b = ButtonAero {
            instance_count: 1,
            total_height: 0.008,
            outer_diameter: 0.011,
            inner_diameter: 0.006,
            inner_height: 0.004,
            ..ButtonAero::default()
        };
        let mut c = Conditions::new(0.05, 0.002);
        c.set_mach(0.5);
        let area = 0.008 * 0.011 - (0.011 - 0.006) * 0.004;
        let free = interpolate_list(&CD_DOMAIN, &CD_RANGE, 0.5) * area / 0.002;
        for x in [0.0, -0.05] {
            let cd = button_pressure_cd(&b, &[x], &c, 1.0);
            assert!((cd - free).abs() < 1e-12, "{x}: {cd}, {free}");
        }
        assert!(button_pressure_cd(&b, &[0.2], &c, 1.0) < free);
        let flat = ButtonAero {
            total_height: 0.0,
            inner_height: 0.0,
            ..b
        };
        assert_eq!(button_pressure_cd(&flat, &[0.2], &c, 1.0), 0.0);
        let none = ButtonAero {
            instance_count: 0,
            ..b
        };
        assert_eq!(button_pressure_cd(&none, &[], &c, 1.0), 0.0);
    }
}
