//! NACA1307FinBodyInterference.calculate: the fin-in-body factor, the body carryover and the carryover's CP, for a
//! trapezoidal fin pair on a constant-radius body. The front end decides applicability (isApplicable) and passes the
//! geometry; the wing-incidence factor, which only roll reads, is not computed here.
use super::math::{EPSILON, clamp, jmax, pow2};
use core::f64::consts::PI;

const SUBSONIC_MACH: f64 = 0.9;
const SUPERSONIC_MACH: f64 = 1.5;
const MAX_CHART_RADIUS_SEMISPAN_RATIO: f64 = 0.6;
const EDGE_EPSILON: f64 = 1.0e-6;
const PLANAR_CRITERION: f64 = 4.0;
const PLANAR_TRANSITION_WIDTH: f64 = 0.25;
const BETA_M_LIMIT_EPSILON: f64 = 1.0e-10;
const CHART_3_MINIMUM_BETA_ASPECT_RATIO: f64 = 2.0;
const CHART_3_TRANSITION_WIDTH: f64 = 0.25;
const CHART_3_RADIUS_SEMISPAN_RATIO: [f64; 10] =
    [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.60, 0.80, 1.0];
const CHART_3_BETA_ASPECT_RATIO: [f64; 3] = [2.0, 3.0, 4.0];
const CHART_3_INCIDENCE_FACTOR: [[f64; 10]; 3] = [
    [
        1.000, 0.944, 0.875, 0.852, 0.865, 0.905, 0.925, 0.960, 0.985, 1.000,
    ],
    [
        1.000, 0.945, 0.915, 0.920, 0.940, 0.960, 0.973, 0.990, 0.998, 1.000,
    ],
    [
        1.000, 0.960, 0.944, 0.950, 0.965, 0.978, 0.986, 0.996, 1.000, 1.000,
    ],
];

const CHART_RADIUS_SEMISPAN_RATIO: [f64; 4] = [0.0, 0.2, 0.4, 0.6];

const CHART_15_GUIDE_NORMALIZED_CRITERION: [f64; 9] =
    [0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0];
const CHART_15_GUIDE_PLANAR_WEIGHT: [f64; 9] =
    [0.0, 0.23, 0.43, 0.61, 0.75, 0.86, 0.94, 0.985, 1.0];
const CHART_15_RECTANGULAR_NORMALIZED_CRITERION: [f64; 5] = [0.0, 0.25, 0.5, 0.75, 1.0];
const CHART_15_RECTANGULAR_PLANAR_WEIGHT: [[f64; 5]; 4] = [
    [0.0, 0.10, 0.70, 0.94, 1.0],
    [0.0, 0.359, 0.705, 0.872, 1.0],
    [0.0, 0.336, 0.690, 0.858, 1.0],
    [0.0, 0.275, 0.550, 0.775, 1.0],
];
const CHART_15_RADIUS_PROGRESS_SCALE: [[[f64; 4]; 3]; 3] = [
    [
        [1.00, 0.98, 0.94, 0.90],
        [1.00, 0.97, 0.92, 0.87],
        [1.00, 0.97, 0.92, 0.87],
    ],
    [
        [1.00, 0.98, 0.93, 0.88],
        [1.00, 0.98, 0.93, 0.88],
        [1.00, 0.97, 0.92, 0.87],
    ],
    [
        [1.00, 1.00, 1.00, 1.00],
        [1.00, 0.98, 0.94, 0.90],
        [1.00, 0.97, 0.92, 0.87],
    ],
];

#[allow(clippy::excessive_precision)]
const GAUSS_NODES: [f64; 16] = [
    -0.9894009349916499,
    -0.9445750230732326,
    -0.8656312023878318,
    -0.7554044083550030,
    -0.6178762444026438,
    -0.4580167776572274,
    -0.2816035507792589,
    -0.0950125098376374,
    0.0950125098376374,
    0.2816035507792589,
    0.4580167776572274,
    0.6178762444026438,
    0.7554044083550030,
    0.8656312023878318,
    0.9445750230732326,
    0.9894009349916499,
];
#[allow(clippy::excessive_precision)]
const GAUSS_WEIGHTS: [f64; 16] = [
    0.0271524594117541,
    0.0622535239386479,
    0.0951585116824928,
    0.1246289712555339,
    0.1495959888165767,
    0.1691565193950025,
    0.1826034150449236,
    0.1894506104550685,
    0.1894506104550685,
    0.1826034150449236,
    0.1691565193950025,
    0.1495959888165767,
    0.1246289712555339,
    0.0951585116824928,
    0.0622535239386479,
    0.0271524594117541,
];

const CHART_16_BETA_ASPECT_RATIO: [f64; 17] = [
    0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0,
];
const CHART_16_LIFTING_LINE_WEIGHT: [[[f64; 17]; 3]; 3] = [
    [
        [
            0.0, 0.48, 0.68, 0.80, 0.88, 0.93, 0.96, 0.98, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
        [
            0.0, 0.44, 0.67, 0.80, 0.88, 0.93, 0.96, 0.98, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
        [
            0.0, 0.45, 0.66, 0.79, 0.86, 0.91, 0.94, 0.97, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
    ],
    [
        [
            0.0, 0.35, 0.57, 0.71, 0.82, 0.90, 0.95, 0.99, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
        [
            0.0, 0.34, 0.54, 0.70, 0.82, 0.90, 0.94, 0.97, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
        [
            0.0, 0.45, 0.66, 0.79, 0.86, 0.91, 0.94, 0.97, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
    ],
    [
        [
            0.0, 0.15, 0.29, 0.41, 0.53, 0.64, 0.73, 0.80, 0.86, 0.90, 0.94, 0.96, 0.98, 0.99, 1.0,
            1.0, 1.0,
        ],
        [
            0.0, 0.30, 0.50, 0.65, 0.76, 0.84, 0.90, 0.95, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
        [
            0.0, 0.45, 0.66, 0.79, 0.86, 0.91, 0.94, 0.97, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            1.0,
        ],
    ],
];
const CHART_16_RADIUS_BETA_SCALE: [[[f64; 4]; 3]; 3] = [
    [
        [1.00, 1.05, 1.10, 1.15],
        [1.00, 1.02, 1.04, 1.06],
        [1.00, 1.00, 1.00, 1.00],
    ],
    [
        [1.00, 1.15, 1.10, 1.05],
        [1.00, 1.08, 1.05, 1.02],
        [1.00, 1.00, 1.00, 1.00],
    ],
    [
        [1.00, 1.75, 1.75, 1.75],
        [1.00, 1.12, 1.08, 1.05],
        [1.00, 1.00, 1.00, 1.00],
    ],
];

/// The model's constructor arguments.
#[derive(Clone, Copy, Debug)]
pub struct Naca1307 {
    pub body_radius: f64,
    pub exposed_span: f64,
    pub root_chord: f64,
    pub tip_chord: f64,
    pub leading_edge_sweep: f64,
    pub aspect_ratio: f64,
    pub body_end: f64,
}

/// NACA1307FinBodyInterference.Result without the incidence factor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interference {
    pub fin_factor: f64,
    pub body_factor: f64,
    pub body_cp: f64,
}

#[derive(Clone, Copy, Debug)]
struct BodyResult {
    factor: f64,
    cp: f64,
}

struct PressureIntegral {
    lift: f64,
    moment: f64,
    beta_m: f64,
}

/// calculateFinInBodyFactor: equation 14 with tau = r/s.
pub fn fin_in_body_factor(tau: f64) -> f64 {
    if !(tau > EDGE_EPSILON) {
        return 1.0;
    }
    if tau >= 1.0 {
        return 2.0;
    }
    let inverse_tau = 1.0 / tau;
    let angle = 0.5 * libm::atan(0.5 * (inverse_tau - tau)) + PI / 4.0;
    let braces = (1.0 + libm::pow(tau, 4.0)) * angle
        - pow2(tau) * (inverse_tau - tau + 2.0 * libm::atan(tau));
    (2.0 / PI) * braces / pow2(1.0 - tau)
}

/// calculateWingIncidenceFactor(radiusSemispanRatio): equation 19, fin lift for wing incidence on a zero-angle body.
pub fn wing_incidence_factor_slender(radius_semispan_ratio: f64) -> f64 {
    if !(radius_semispan_ratio > EDGE_EPSILON) {
        return 1.0;
    }
    if radius_semispan_ratio >= 1.0 {
        return 1.0;
    }
    let tau = 1.0 / radius_semispan_ratio;
    let tau_squared = pow2(tau);
    let tau_minus_one = tau - 1.0;
    let angle = libm::asin(clamp((tau_squared - 1.0) / (tau_squared + 1.0), -1.0, 1.0));
    let common = pow2(tau_squared + 1.0) / (tau_squared * pow2(tau_minus_one));
    let braces = pow2(PI) * pow2(tau + 1.0) / (4.0 * tau_squared) + PI * common * angle
        - 2.0 * PI * (tau + 1.0) / (tau * tau_minus_one)
        + common * pow2(angle)
        - 4.0 * (tau + 1.0) * angle / (tau * tau_minus_one)
        + 8.0 / pow2(tau_minus_one) * libm::log((tau_squared + 1.0) / (2.0 * tau));
    braces / pow2(PI)
}

/// calculateWingIncidenceFactor(ratio, mach, aspectRatio, rectangular): chart 3 for a rectangular wing above
/// beta A = 2, equation 19 otherwise.
pub fn wing_incidence_factor(
    radius_semispan_ratio: f64,
    mach: f64,
    aspect_ratio: f64,
    rectangular: bool,
) -> f64 {
    let slender = wing_incidence_factor_slender(radius_semispan_ratio);
    if !rectangular || !(mach > 1.0) || !(aspect_ratio > EPSILON) {
        return slender;
    }
    let beta = libm::sqrt(pow2(mach) - 1.0);
    let beta_aspect_ratio = beta * aspect_ratio;
    if !(beta_aspect_ratio > CHART_3_MINIMUM_BETA_ASPECT_RATIO) {
        return slender;
    }
    let chart = interpolate_chart_three(beta_aspect_ratio, radius_semispan_ratio);
    if beta_aspect_ratio < CHART_3_MINIMUM_BETA_ASPECT_RATIO + CHART_3_TRANSITION_WIDTH {
        let fraction =
            (beta_aspect_ratio - CHART_3_MINIMUM_BETA_ASPECT_RATIO) / CHART_3_TRANSITION_WIDTH;
        return interpolate(slender, chart, smooth_step(clamp(fraction, 0.0, 1.0)));
    }
    chart
}

fn interpolate_chart_three(beta_aspect_ratio: f64, radius_semispan_ratio: f64) -> f64 {
    let radius = clamp(radius_semispan_ratio, 0.0, 1.0);
    let two = interpolate_curve(
        &CHART_3_RADIUS_SEMISPAN_RATIO,
        &CHART_3_INCIDENCE_FACTOR[0],
        radius,
    );
    let three = interpolate_curve(
        &CHART_3_RADIUS_SEMISPAN_RATIO,
        &CHART_3_INCIDENCE_FACTOR[1],
        radius,
    );
    let four = interpolate_curve(
        &CHART_3_RADIUS_SEMISPAN_RATIO,
        &CHART_3_INCIDENCE_FACTOR[2],
        radius,
    );
    if beta_aspect_ratio <= CHART_3_BETA_ASPECT_RATIO[1] {
        return interpolate(
            two,
            three,
            (beta_aspect_ratio - CHART_3_BETA_ASPECT_RATIO[0])
                / (CHART_3_BETA_ASPECT_RATIO[1] - CHART_3_BETA_ASPECT_RATIO[0]),
        );
    }
    if beta_aspect_ratio <= CHART_3_BETA_ASPECT_RATIO[2] {
        return interpolate(
            three,
            four,
            (beta_aspect_ratio - CHART_3_BETA_ASPECT_RATIO[1])
                / (CHART_3_BETA_ASPECT_RATIO[2] - CHART_3_BETA_ASPECT_RATIO[1]),
        );
    }
    let reciprocal_fraction = 1.0 - CHART_3_BETA_ASPECT_RATIO[2] / beta_aspect_ratio;
    interpolate(four, 1.0, clamp(reciprocal_fraction, 0.0, 1.0))
}

/// calculateSlenderBodyInFinFactor: equation 21 through its identity with equation 14.
pub fn slender_body_in_fin_factor(tau: f64, fin_factor: f64) -> f64 {
    jmax(0.0, pow2(1.0 + tau) - fin_factor)
}

fn interpolate(start: f64, end: f64, fraction: f64) -> f64 {
    start + fraction * (end - start)
}

fn smooth_step(value: f64) -> f64 {
    value * value * (3.0 - 2.0 * value)
}

fn interpolate_curve(abscissae: &[f64], ordinates: &[f64], abscissa: f64) -> f64 {
    if abscissa <= abscissae[0] {
        return ordinates[0];
    }
    for i in 1..abscissae.len() {
        if abscissa <= abscissae[i] {
            let fraction = (abscissa - abscissae[i - 1]) / (abscissae[i] - abscissae[i - 1]);
            return interpolate(ordinates[i - 1], ordinates[i], fraction);
        }
    }
    ordinates[ordinates.len() - 1]
}

fn interpolate_radius_family(
    r0: f64,
    r2: f64,
    r4: f64,
    r6: f64,
    radius_semispan_ratio: f64,
) -> f64 {
    let radius = clamp(radius_semispan_ratio, 0.0, MAX_CHART_RADIUS_SEMISPAN_RATIO);
    if radius <= CHART_RADIUS_SEMISPAN_RATIO[1] {
        return interpolate(r0, r2, radius / CHART_RADIUS_SEMISPAN_RATIO[1]);
    }
    if radius <= CHART_RADIUS_SEMISPAN_RATIO[2] {
        return interpolate(
            r2,
            r4,
            (radius - CHART_RADIUS_SEMISPAN_RATIO[1])
                / (CHART_RADIUS_SEMISPAN_RATIO[2] - CHART_RADIUS_SEMISPAN_RATIO[1]),
        );
    }
    interpolate(
        r4,
        r6,
        (radius - CHART_RADIUS_SEMISPAN_RATIO[2])
            / (CHART_RADIUS_SEMISPAN_RATIO[3] - CHART_RADIUS_SEMISPAN_RATIO[2]),
    )
}

fn interpolate_body_result(start: BodyResult, end: BodyResult, fraction: f64) -> BodyResult {
    let factor = interpolate(start.factor, end.factor, fraction);
    let moment_factor = interpolate(start.factor * start.cp, end.factor * end.cp, fraction);
    let cp = if factor > EPSILON {
        moment_factor / factor
    } else {
        0.0
    };
    BodyResult { factor, cp }
}

fn chart15_radius_curve(
    sweep: usize,
    taper: usize,
    radius: usize,
    normalized_criterion: f64,
) -> f64 {
    if sweep == 0 && taper == 2 {
        return interpolate_curve(
            &CHART_15_RECTANGULAR_NORMALIZED_CRITERION,
            &CHART_15_RECTANGULAR_PLANAR_WEIGHT[radius],
            normalized_criterion,
        );
    }
    let scaled = clamp(
        normalized_criterion * CHART_15_RADIUS_PROGRESS_SCALE[sweep][taper][radius],
        0.0,
        1.0,
    );
    interpolate_curve(
        &CHART_15_GUIDE_NORMALIZED_CRITERION,
        &CHART_15_GUIDE_PLANAR_WEIGHT,
        scaled,
    )
}

fn chart15_radius_family(sweep: usize, taper: usize, normalized_criterion: f64, rs: f64) -> f64 {
    let r0 = chart15_radius_curve(sweep, taper, 0, normalized_criterion);
    let r2 = chart15_radius_curve(sweep, taper, 1, normalized_criterion);
    let r4 = chart15_radius_curve(sweep, taper, 2, normalized_criterion);
    let r6 = chart15_radius_curve(sweep, taper, 3, normalized_criterion);
    interpolate_radius_family(r0, r2, r4, r6, rs)
}

fn chart15_taper_family(sweep: usize, taper_ratio: f64, normalized_criterion: f64, rs: f64) -> f64 {
    let zero = chart15_radius_family(sweep, 0, normalized_criterion, rs);
    let half = chart15_radius_family(sweep, 1, normalized_criterion, rs);
    let full = chart15_radius_family(sweep, 2, normalized_criterion, rs);
    if taper_ratio <= 0.5 {
        return interpolate(zero, half, 2.0 * taper_ratio);
    }
    interpolate(half, full, 2.0 * taper_ratio - 1.0)
}

fn chart16_radius_curve(sweep: usize, taper: usize, radius: usize, beta_aspect_ratio: f64) -> f64 {
    let scaled = beta_aspect_ratio * CHART_16_RADIUS_BETA_SCALE[sweep][taper][radius];
    interpolate_curve(
        &CHART_16_BETA_ASPECT_RATIO,
        &CHART_16_LIFTING_LINE_WEIGHT[sweep][taper],
        scaled,
    )
}

fn chart16_radius_family(sweep: usize, taper: usize, beta_aspect_ratio: f64, rs: f64) -> f64 {
    let r0 = chart16_radius_curve(sweep, taper, 0, beta_aspect_ratio);
    let r2 = chart16_radius_curve(sweep, taper, 1, beta_aspect_ratio);
    let r4 = chart16_radius_curve(sweep, taper, 2, beta_aspect_ratio);
    let r6 = chart16_radius_curve(sweep, taper, 3, beta_aspect_ratio);
    interpolate_radius_family(r0, r2, r4, r6, rs)
}

fn chart16_taper_family(sweep: usize, taper_ratio: f64, beta_aspect_ratio: f64, rs: f64) -> f64 {
    let zero = chart16_radius_family(sweep, 0, beta_aspect_ratio, rs);
    let half = chart16_radius_family(sweep, 1, beta_aspect_ratio, rs);
    let full = chart16_radius_family(sweep, 2, beta_aspect_ratio, rs);
    if taper_ratio <= 0.5 {
        return interpolate(zero, half, 2.0 * taper_ratio);
    }
    interpolate(half, full, 2.0 * taper_ratio - 1.0)
}

fn planar_pressure_kernel(beta: f64, m: f64, beta_m: f64, eta: f64, xi: f64) -> f64 {
    if beta_m.is_infinite() {
        return libm::acos(clamp(beta * eta / xi, -1.0, 1.0));
    }
    if beta_m > 1.0 {
        let argument = (xi / beta + beta_m * eta) / (eta + m * xi);
        return libm::acos(clamp(argument, -1.0, 1.0));
    }
    let argument = (xi / beta - eta) / (eta + m * xi);
    libm::sqrt(jmax(0.0, argument))
}

impl Naca1307 {
    fn radius_semispan_ratio(&self) -> f64 {
        self.body_radius / (self.body_radius + self.exposed_span)
    }

    fn leading_edge_sweep_fraction(&self) -> f64 {
        let maximum_sweep = self.root_chord - self.tip_chord;
        if maximum_sweep <= EDGE_EPSILON {
            return 0.0;
        }
        clamp(self.leading_edge_sweep / maximum_sweep, 0.0, 1.0)
    }

    fn slender_body_cp(&self) -> f64 {
        self.leading_edge_sweep / 2.0
    }

    /// Appendix D, equation D5, for the quarter-chord line.
    fn lifting_line_body_cp(&self) -> f64 {
        let mut weighted_offset = 0.0;
        let mut total_weight = 0.0;
        let scale = self.exposed_span / 2.0;
        for i in 0..GAUSS_NODES.len() {
            let offset = scale * (GAUSS_NODES[i] + 1.0);
            let eta = self.body_radius + offset;
            let circulation = libm::sqrt(jmax(0.0, 1.0 - pow2(offset / self.exposed_span)));
            let weight = GAUSS_WEIGHTS[i] * circulation / pow2(eta);
            total_weight += weight;
            weighted_offset += weight * offset;
        }
        if !(total_weight > EPSILON) {
            return self.root_chord / 4.0;
        }
        let quarter_chord_sweep =
            self.leading_edge_sweep + self.tip_chord / 4.0 - self.root_chord / 4.0;
        self.root_chord / 4.0
            + (weighted_offset / total_weight) * quarter_chord_sweep / self.exposed_span
    }

    fn chart15(&self, normalized_criterion: f64, rs: f64) -> f64 {
        let taper_ratio = self.tip_chord / self.root_chord;
        let le = self.leading_edge_sweep_fraction();
        let no_leading = chart15_taper_family(0, taper_ratio, normalized_criterion, rs);
        let no_midchord = chart15_taper_family(1, taper_ratio, normalized_criterion, rs);
        let no_trailing = chart15_taper_family(2, taper_ratio, normalized_criterion, rs);
        if le <= 0.5 {
            return interpolate(no_leading, no_midchord, 2.0 * le);
        }
        interpolate(no_midchord, no_trailing, 2.0 * le - 1.0)
    }

    fn chart16(&self, beta_aspect_ratio: f64, rs: f64) -> f64 {
        let taper_ratio = self.tip_chord / self.root_chord;
        let le = self.leading_edge_sweep_fraction();
        let no_leading = chart16_taper_family(0, taper_ratio, beta_aspect_ratio, rs);
        let no_midchord = chart16_taper_family(1, taper_ratio, beta_aspect_ratio, rs);
        let no_trailing = chart16_taper_family(2, taper_ratio, beta_aspect_ratio, rs);
        if le <= 0.5 {
            return interpolate(no_leading, no_midchord, 2.0 * le);
        }
        interpolate(no_midchord, no_trailing, 2.0 * le - 1.0)
    }

    fn subsonic_body_result(&self, mach: f64, fin_factor: f64) -> BodyResult {
        let factor = slender_body_in_fin_factor(self.radius_semispan_ratio(), fin_factor);
        let beta = libm::sqrt(jmax(0.0, 1.0 - pow2(mach)));
        let chart_weight = self.chart16(beta * self.aspect_ratio, self.radius_semispan_ratio());
        let slender_cp = self.slender_body_cp();
        let lifting_line_cp = self.lifting_line_body_cp();
        BodyResult {
            factor,
            cp: interpolate(slender_cp, lifting_line_cp, chart_weight),
        }
    }

    fn planar_criterion(&self, beta: f64) -> f64 {
        let taper_ratio = self.tip_chord / self.root_chord;
        (1.0 + taper_ratio)
            * self.aspect_ratio
            * (beta + self.leading_edge_sweep / self.exposed_span)
    }

    fn planar_boundary_beta(&self) -> f64 {
        let taper_ratio = self.tip_chord / self.root_chord;
        let sweep_contribution = self.aspect_ratio * self.leading_edge_sweep / self.exposed_span;
        let beta_aspect_ratio = PLANAR_CRITERION / (1.0 + taper_ratio) - sweep_contribution;
        beta_aspect_ratio / self.aspect_ratio
    }

    fn planar_pressure_integral(&self, beta: f64) -> PressureIntegral {
        let diameter = 2.0 * self.body_radius;
        let eta_end = super::math::jmin(diameter, self.body_end / beta);
        if !(eta_end > EPSILON) {
            return PressureIntegral {
                lift: 0.0,
                moment: 0.0,
                beta_m: f64::NAN,
            };
        }
        let mut m = if self.leading_edge_sweep <= EDGE_EPSILON {
            f64::INFINITY
        } else {
            self.exposed_span / self.leading_edge_sweep
        };
        let mut beta_m = beta * m;
        if beta_m.is_finite() && (beta_m - 1.0).abs() < BETA_M_LIMIT_EPSILON {
            beta_m = 1.0;
            m = 1.0 / beta;
        }
        let mut lift_integral = 0.0;
        let mut moment_integral = 0.0;
        let eta_scale = eta_end / 2.0;
        for i in 0..GAUSS_NODES.len() {
            let eta = eta_scale * (GAUSS_NODES[i] + 1.0);
            let lower = beta * eta;
            let upper = super::math::jmin(self.root_chord + lower, self.body_end);
            if !(upper > lower) {
                continue;
            }
            let xi_scale = (upper - lower) / 2.0;
            let xi_center = (upper + lower) / 2.0;
            let mut strip_lift = 0.0;
            let mut strip_moment = 0.0;
            for j in 0..GAUSS_NODES.len() {
                let xi = xi_center + xi_scale * GAUSS_NODES[j];
                let pressure = planar_pressure_kernel(beta, m, beta_m, eta, xi);
                let weight = GAUSS_WEIGHTS[j];
                strip_lift += weight * pressure;
                strip_moment += weight * xi * pressure;
            }
            lift_integral += GAUSS_WEIGHTS[i] * xi_scale * strip_lift;
            moment_integral += GAUSS_WEIGHTS[i] * xi_scale * strip_moment;
        }
        lift_integral *= eta_scale;
        moment_integral *= eta_scale;
        PressureIntegral {
            lift: lift_integral,
            moment: moment_integral,
            beta_m,
        }
    }

    fn integrate_planar_body_pressure(&self, beta: f64, slope: f64) -> BodyResult {
        let integral = self.planar_pressure_integral(beta);
        if !(integral.lift > EPSILON) {
            return BodyResult {
                factor: 0.0,
                cp: 0.0,
            };
        }
        let exposed_wing_area = self.exposed_span * (self.root_chord + self.tip_chord);
        let beta_m = integral.beta_m;
        let factor = if beta_m > 1.0 || beta_m.is_infinite() {
            let edge_factor = if beta_m.is_infinite() {
                1.0
            } else {
                beta_m / libm::sqrt(pow2(beta_m) - 1.0)
            };
            8.0 * edge_factor * integral.lift / (PI * beta * exposed_wing_area * slope)
        } else {
            16.0 * libm::pow(beta_m, 1.5) * integral.lift
                / (PI * beta * (beta_m + 1.0) * exposed_wing_area * slope)
        };
        BodyResult {
            factor,
            cp: integral.moment / integral.lift,
        }
    }

    fn low_aspect_supersonic_body_result(
        &self,
        beta: f64,
        slope: f64,
        slender_factor: f64,
    ) -> BodyResult {
        let boundary_beta = self.planar_boundary_beta();
        if !(boundary_beta > EPSILON) {
            return self.integrate_planar_body_pressure(beta, slope);
        }
        let boundary = self.integrate_planar_body_pressure(boundary_beta, slope);
        if !boundary.cp.is_finite() {
            return BodyResult {
                factor: slender_factor,
                cp: self.slender_body_cp(),
            };
        }
        let normalized_criterion = clamp(beta / boundary_beta, 0.0, 1.0);
        let chart_weight = self.chart15(normalized_criterion, self.radius_semispan_ratio());
        BodyResult {
            factor: slender_factor,
            cp: interpolate(self.slender_body_cp(), boundary.cp, chart_weight),
        }
    }

    fn supersonic_body_result(&self, mach: f64, slope: f64, fin_factor: f64) -> BodyResult {
        let slender_factor = slender_body_in_fin_factor(self.radius_semispan_ratio(), fin_factor);
        let slender = BodyResult {
            factor: slender_factor,
            cp: self.slender_body_cp(),
        };
        if !(mach > 1.0) || !(slope > EPSILON) {
            return slender;
        }
        let beta = libm::sqrt(pow2(mach) - 1.0);
        let criterion = self.planar_criterion(beta);
        let low_aspect = self.low_aspect_supersonic_body_result(beta, slope, slender_factor);
        if criterion <= PLANAR_CRITERION {
            return low_aspect;
        }
        let planar = self.integrate_planar_body_pressure(beta, slope);
        if !planar.factor.is_finite() || !planar.cp.is_finite() || planar.factor < 0.0 {
            return low_aspect;
        }
        if criterion < PLANAR_CRITERION + PLANAR_TRANSITION_WIDTH {
            let fraction = (criterion - PLANAR_CRITERION) / PLANAR_TRANSITION_WIDTH;
            return interpolate_body_result(
                low_aspect,
                planar,
                smooth_step(clamp(fraction, 0.0, 1.0)),
            );
        }
        planar
    }

    /// NACA1307FinBodyInterference.calculate(mach, wingLiftCurveSlope).
    pub fn calculate(&self, mach: f64, wing_lift_curve_slope: f64) -> Interference {
        let fin_factor = fin_in_body_factor(self.radius_semispan_ratio());
        let body = if mach <= SUBSONIC_MACH {
            self.subsonic_body_result(mach, fin_factor)
        } else if mach >= SUPERSONIC_MACH {
            self.supersonic_body_result(mach, wing_lift_curve_slope, fin_factor)
        } else {
            let subsonic = self.subsonic_body_result(SUBSONIC_MACH, fin_factor);
            let supersonic =
                self.supersonic_body_result(SUPERSONIC_MACH, wing_lift_curve_slope, fin_factor);
            let fraction = (mach - SUBSONIC_MACH) / (SUPERSONIC_MACH - SUBSONIC_MACH);
            interpolate_body_result(subsonic, supersonic, fraction)
        };
        Interference {
            fin_factor,
            body_factor: body.factor,
            body_cp: body.cp,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> Naca1307 {
        Naca1307 {
            body_radius: 0.025,
            exposed_span: 0.05,
            root_chord: 0.08,
            tip_chord: 0.04,
            leading_edge_sweep: 0.03,
            aspect_ratio: 2.0 * 0.05 * 0.05 / (0.05 * 0.06),
            body_end: 0.1,
        }
    }

    #[test]
    fn fin_factor_runs_from_one_to_two() {
        assert_eq!(fin_in_body_factor(0.0), 1.0);
        assert_eq!(fin_in_body_factor(1.0), 2.0);
        let mid = fin_in_body_factor(0.3);
        assert!(mid > 1.0 && mid < 2.0);
        // Slender-body total: fin plus carryover is (1 + tau)^2.
        assert!((slender_body_in_fin_factor(0.3, mid) + mid - pow2(1.3)).abs() < 1e-15);
    }

    #[test]
    fn incidence_factor_is_one_without_a_body_and_uses_chart_three_for_wide_rectangles() {
        assert_eq!(wing_incidence_factor_slender(0.0), 1.0);
        let mid = wing_incidence_factor_slender(0.3);
        assert!(mid > 0.8 && mid < 1.2, "{mid}");
        assert_eq!(wing_incidence_factor(0.3, 0.5, 3.0, true), mid);
        assert_eq!(
            wing_incidence_factor(0.3, 3.0, 3.0, true),
            interpolate_chart_three(libm::sqrt(8.0) * 3.0, 0.3)
        );
    }

    #[test]
    fn subsonic_cp_lies_between_the_slender_and_lifting_line_ends() {
        let m = model();
        let r = m.calculate(0.3, 3.0);
        let (a, b) = (m.slender_body_cp(), m.lifting_line_body_cp());
        assert!(r.body_cp >= a.min(b) && r.body_cp <= a.max(b));
        assert_eq!(
            r.body_factor,
            slender_body_in_fin_factor(m.radius_semispan_ratio(), r.fin_factor)
        );
    }

    #[test]
    fn supersonic_and_transonic_results_are_finite() {
        let m = model();
        for mach in [1.0, 1.2, 1.5, 2.0, 3.0, 5.0] {
            let r = m.calculate(mach, 2.5);
            assert!(
                r.body_factor.is_finite() && r.body_cp.is_finite(),
                "Mach {mach}: {r:?}"
            );
        }
        // A wide, unswept fin at high Mach takes the planar integration.
        let wide = Naca1307 {
            leading_edge_sweep: 0.0,
            tip_chord: 0.08,
            aspect_ratio: 4.0,
            body_end: 0.2,
            ..model()
        };
        assert!(wide.planar_criterion(libm::sqrt(8.0)) > PLANAR_CRITERION);
        let r = wide.calculate(3.0, 1.0);
        assert!(r.body_factor > 0.0 && r.body_cp > 0.0);
    }
}
