//! RocketComponentCalc's CP position along the mean aerodynamic chord, shared by fins and tube fins.

pub const SUBSONIC_CP_POS: f64 = 0.25;
const TRANSONIC_CP_START_MACH: f64 = 0.5;
const TRANSONIC_CP_END_MACH: f64 = 2.0;
const SUPERSONIC_CP_OFFSET: f64 = 0.67;
const SUPERSONIC_CP_VALIDITY_BOUNDARY: f64 = 1.0;
const MONOTONIC_QUINTIC_SLOPE_RATIO: f64 = 5.0 / 3.0;

fn low_ar_cp_bridge_start() -> f64 {
    (SUPERSONIC_CP_OFFSET - SUBSONIC_CP_POS) / (1.0 - 2.0 * SUBSONIC_CP_POS)
}

/// RocketComponentCalc.supersonicCPPos.
pub fn supersonic_cp_pos(ar_beta: f64) -> f64 {
    let start = low_ar_cp_bridge_start();
    if ar_beta <= start {
        return SUBSONIC_CP_POS;
    }
    if ar_beta >= SUPERSONIC_CP_VALIDITY_BOUNDARY {
        return source_position(ar_beta);
    }
    let width = SUPERSONIC_CP_VALIDITY_BOUNDARY - start;
    let t = (ar_beta - start) / width;
    let t2 = t * t;
    let t3 = t2 * t;
    let source_pos = source_position(SUPERSONIC_CP_VALIDITY_BOUNDARY);
    let source_grad = source_gradient(SUPERSONIC_CP_VALIDITY_BOUNDARY);
    let start_basis = 2.0 * t3 - 3.0 * t2 + 1.0;
    let end_basis = -2.0 * t3 + 3.0 * t2;
    let end_gradient_basis = t3 - t2;
    start_basis * SUBSONIC_CP_POS
        + end_basis * source_pos
        + end_gradient_basis * width * source_grad
}

/// RocketComponentCalc.transonicCPPos, Mach 0.5 to 2.
pub fn transonic_cp_pos(mach: f64, aspect_ratio: f64) -> f64 {
    let mach_range = TRANSONIC_CP_END_MACH - TRANSONIC_CP_START_MACH;
    let t = (mach - TRANSONIC_CP_START_MACH) / mach_range;
    let ar_beta_at_mach2 = aspect_ratio * libm::sqrt(3.0);
    let endpoint_position = supersonic_cp_pos(ar_beta_at_mach2);
    let delta = endpoint_position - SUBSONIC_CP_POS;
    if delta <= 0.0 {
        return SUBSONIC_CP_POS;
    }
    let normalized_endpoint_slope = ar_beta_at_mach2 * supersonic_cp_gradient(ar_beta_at_mach2);
    let slope_ratio = normalized_endpoint_slope / delta;
    if slope_ratio <= MONOTONIC_QUINTIC_SLOPE_RATIO {
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;
        return SUBSONIC_CP_POS
            + (10.0 * delta - 6.0 * normalized_endpoint_slope) * t2
            + (-20.0 * delta + 14.0 * normalized_endpoint_slope) * t3
            + (15.0 * delta - 11.0 * normalized_endpoint_slope) * t4
            + (3.0 * normalized_endpoint_slope - 4.0 * delta) * t5;
    }
    let t2 = t * t;
    let t3 = t2 * t;
    let limiting_quintic = t3 * (10.0 / 3.0 - (10.0 / 3.0) * t + t2);
    SUBSONIC_CP_POS
        + delta
            * libm::pow(
                limiting_quintic,
                slope_ratio / MONOTONIC_QUINTIC_SLOPE_RATIO,
            )
}

fn source_position(ar_beta: f64) -> f64 {
    (ar_beta - SUPERSONIC_CP_OFFSET) / (2.0 * ar_beta - 1.0)
}

fn source_gradient(ar_beta: f64) -> f64 {
    let denominator = 2.0 * ar_beta - 1.0;
    (2.0 * SUPERSONIC_CP_OFFSET - 1.0) / (denominator * denominator)
}

fn supersonic_cp_gradient(ar_beta: f64) -> f64 {
    let start = low_ar_cp_bridge_start();
    if ar_beta <= start {
        return 0.0;
    }
    if ar_beta >= SUPERSONIC_CP_VALIDITY_BOUNDARY {
        return source_gradient(ar_beta);
    }
    let width = SUPERSONIC_CP_VALIDITY_BOUNDARY - start;
    let t = (ar_beta - start) / width;
    let t2 = t * t;
    let source_pos = source_position(SUPERSONIC_CP_VALIDITY_BOUNDARY);
    let source_grad = source_gradient(SUPERSONIC_CP_VALIDITY_BOUNDARY);
    let start_basis_gradient = 6.0 * t2 - 6.0 * t;
    let end_basis_gradient = -start_basis_gradient;
    let end_gradient_basis_gradient = 3.0 * t2 - 2.0 * t;
    (start_basis_gradient * SUBSONIC_CP_POS + end_basis_gradient * source_pos) / width
        + end_gradient_basis_gradient * source_grad
}

/// FinSetCalc.calculateCPPos and TubeFinSetCalc.calculateCPPos: quarter chord to Mach 0.5, the empirical formula
/// from Mach 2, the shape-preserving bridge between.
pub fn cp_pos(mach: f64, beta: f64, aspect_ratio: f64) -> f64 {
    if mach <= 0.5 {
        return SUBSONIC_CP_POS;
    }
    if mach >= 2.0 {
        return supersonic_cp_pos(aspect_ratio * beta);
    }
    transonic_cp_pos(mach, aspect_ratio)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quarter_chord_subsonic_and_low_aspect() {
        assert_eq!(cp_pos(0.3, 0.95, 2.0), 0.25);
        assert_eq!(supersonic_cp_pos(0.5), 0.25);
    }

    #[test]
    fn the_bridge_is_continuous_at_both_ends() {
        let start = low_ar_cp_bridge_start();
        assert!((supersonic_cp_pos(start + 1e-9) - 0.25).abs() < 1e-8);
        assert!((supersonic_cp_pos(1.0 - 1e-9) - source_position(1.0)).abs() < 1e-8);
    }

    #[test]
    fn transonic_meets_its_endpoints() {
        assert_eq!(transonic_cp_pos(0.5, 2.0), 0.25);
        let m2 = supersonic_cp_pos(2.0 * libm::sqrt(3.0));
        assert!((transonic_cp_pos(2.0, 2.0) - m2).abs() < 1e-12);
        // A low aspect ratio takes the limiting-quintic branch.
        let low = transonic_cp_pos(1.2, 0.6);
        assert!(low > 0.25 && low < supersonic_cp_pos(0.6 * libm::sqrt(3.0)));
    }
}
