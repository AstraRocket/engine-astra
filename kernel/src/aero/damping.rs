//! BarrowmanStabilityCalculator.calculateDampingMoments: the pitch and yaw damping moments a lateral rotation meets,
//! from the body's length fore and aft of the CG and each fin set's distance from it (getDampingMultiplier). The
//! front end measures the body and the fins once per design (layout.rs, ModelHeader's `damping_*` and DampingFin).
use super::CnaMoments;
use super::conditions::Conditions;
use super::math::{EPSILON, hypot, mmin, pow2};
use crate::layout::{DampingFin, ModelHeader};

/// What getDampingMultiplier caches of the active configuration.
#[derive(Clone, Copy, Debug)]
pub struct DampingBody {
    /// The active body parts' summed length; 0 for none.
    pub length: f64,
    /// Their summed planform area over that length.
    pub diameter: f64,
    /// The foremost front and the aftmost end, m from the nose tip.
    pub fore_x: f64,
    pub aft_x: f64,
}

impl DampingBody {
    pub fn of(h: &ModelHeader) -> Self {
        Self {
            length: h.damping_length,
            diameter: h.damping_diameter,
            fore_x: h.damping_fore_x,
            aft_x: h.damping_aft_x,
        }
    }
}

fn pow3(x: f64) -> f64 {
    x * x * x
}

fn pow4(x: f64) -> f64 {
    (x * x) * (x * x)
}

/// getDampingMultiplier about a CG (m from the nose tip).
pub fn damping_multiplier(
    body: &DampingBody,
    fins: &[DampingFin],
    c: &Conditions,
    cgx: f64,
) -> f64 {
    let mut mul = 0.0;
    if body.length > 0.0 {
        mul = 0.275 * body.diameter / (c.ref_area * c.ref_length);
        mul *= pow4(cgx - body.fore_x) + pow4(body.aft_x - cgx);
    }
    for f in fins {
        mul += 0.6 * f.fins * f.planform_area * pow3((f.midchord_x - cgx).abs())
            / (c.ref_area * c.ref_length);
    }
    mul
}

/// linearDampingMoment: the linear rotary damping, sum CNa (x - cg)² ω / (V d), nothing for a net negative sum.
fn linear_damping_moment(
    s: &CnaMoments,
    cgx: f64,
    lateral_rate: f64,
    velocity: f64,
    ref_length: f64,
) -> f64 {
    let arm2 = s.s2 - 2.0 * cgx * s.s1 + cgx * cgx * s.s0;
    if arm2 > 0.0 {
        arm2 * lateral_rate / (velocity * ref_length)
    } else {
        0.0
    }
}

/// The pitch and yaw damping moments for the rocket's total CN and Cm, about a CG (m from the nose tip). The rates
/// are in rocket coordinates; the moments are in the angle-of-attack plane, turned by theta about the axis.
/// `linear` (Term::PitchYawDamping replaced) adds the linear rotary damping after the clamp.
pub fn damping_moments(
    body: &DampingBody,
    fins: &[DampingFin],
    c: &Conditions,
    cm: f64,
    cn: f64,
    cgx: f64,
    linear: Option<&CnaMoments>,
) -> (f64, f64) {
    let sin_theta = libm::sin(c.theta);
    let cos_theta = libm::cos(c.theta);
    let pitch_rate = cos_theta * c.pitch_rate - sin_theta * c.yaw_rate;
    let yaw_rate = -(cos_theta * c.yaw_rate + sin_theta * c.pitch_rate);
    let lateral_rate = hypot(pitch_rate, yaw_rate);
    let velocity = c.velocity();
    if lateral_rate < EPSILON || velocity < EPSILON {
        return (0.0, 0.0);
    }
    let mul = damping_multiplier(body, fins, c, cgx);
    // Clamped to the moment about the CG.
    let cg_moment = (cm - cn * cgx / c.ref_length).abs();
    let linear = linear.map_or(0.0, |s| {
        linear_damping_moment(s, cgx, lateral_rate, velocity, c.ref_length)
    });
    let magnitude = mmin(mul * pow2(lateral_rate / velocity), cg_moment) + linear;
    (
        magnitude * pitch_rate / lateral_rate,
        magnitude * yaw_rate / lateral_rate,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body() -> DampingBody {
        DampingBody {
            length: 0.6,
            diameter: 0.04,
            fore_x: 0.0,
            aft_x: 0.6,
        }
    }

    #[test]
    fn no_lateral_rate_no_damping() {
        let c = Conditions::new(0.05, 0.002);
        assert_eq!(
            damping_moments(&body(), &[], &c, 0.1, 0.2, 0.3, None),
            (0.0, 0.0)
        );
    }

    #[test]
    fn damping_opposes_the_rate_and_grows_with_the_fins() {
        let mut c = Conditions::new(0.05, 0.002);
        c.set_mach(0.2);
        c.set_pitch_rate(0.5);
        let fins = [DampingFin {
            fins: 3.0,
            planform_area: 0.002,
            midchord_x: 0.55,
        }];
        let bare = damping_multiplier(&body(), &[], &c, 0.35);
        let finned = damping_multiplier(&body(), &fins, &c, 0.35);
        assert!(finned > bare && bare > 0.0);
        let (pitch, yaw) = damping_moments(&body(), &fins, &c, 10.0, 0.0, 0.35, None);
        assert!(pitch > 0.0 && yaw == 0.0);
        // A large rate is clamped to the moment about the CG.
        c.set_pitch_rate(1e6);
        let (clamped, _) = damping_moments(&body(), &fins, &c, 1e-3, 0.0, 0.35, None);
        assert_eq!(clamped, 1e-3);
    }
}
