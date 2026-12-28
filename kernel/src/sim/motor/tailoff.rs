//! mmrocket-sim's tail-off of a burning motor's two nozzle terms (their v0.265 default, "sep-linear"), as engine-java's
//! `NozzleTailoff` shim has it: the pressure thrust A_e (P_ref - P) and the base-drag relief of the exit area. Both
//! assume a nozzle flowing full; as the thrust falls the flow separates and they overstate. Per motor copy, with
//! eps = (d_e / d_t)^2 and A_t = pi d_t^2 / 4:
//!
//! - f = min(1, F / F_sep,stand) scales the pressure thrust and r = min(1, F / F_sep,flight) the relief, F the copy's
//!   curve thrust. Both are exactly 1 above F_sep, so the main burn is unchanged, and exactly 0 at F = 0.
//! - F_sep is the stand thrust eta P_c A_t C_F,total(P_c / P_ref) at the chamber pressure where the isentropic full-flow
//!   exit pressure q P_c equals psi P_ref (stand, a per-motor constant) or psi P_h (flight, the free-stream static
//!   pressure). gamma 1.20, eta 0.96 and psi 0.40, the Summerfield criterion.
//! - C_F,total is NASA SP-8039 (1971): eq. (22) at full flow, eqs. (66) to (67) once eq. (32), read in the physical
//!   sense, says the flow has separated.
//! - An F_sep that is not positive and finite gives 1, as does an exit no wider than the throat (eps <= 1 + 1e-9).
use crate::aero::math::pow2;
use crate::front::math::jpow;
use core::f64::consts::PI;

/// The stand reference, the pressure thrust's own.
const P_REF: f64 = 101325.0;
const GAMMA: f64 = 1.20;
const ETA: f64 = 0.96;
const PSI: f64 = 0.40;
const NEWTON_STEPS: usize = 40;
const B: f64 = (GAMMA - 1.0) / 2.0;
const A: f64 = 2.0 / (GAMMA + 1.0);
const K: f64 = (GAMMA + 1.0) / (2.0 * (GAMMA - 1.0));
const GM1G: f64 = (GAMMA - 1.0) / GAMMA;
const PRESSURE_EXPONENT: f64 = -GAMMA / (GAMMA - 1.0);

fn momentum_scale() -> f64 {
    f64::sqrt((2.0 * GAMMA * GAMMA / (GAMMA - 1.0)) * jpow(A, (GAMMA + 1.0) / (GAMMA - 1.0)))
}

fn throat_pressure_ratio() -> f64 {
    jpow(1.0 + B, PRESSURE_EXPONENT)
}

fn area_ratio(mach: f64) -> f64 {
    (1.0 / mach) * jpow(A * (1.0 + B * mach * mach), K)
}

/// The supersonic Mach for an area ratio eps > 1 (a fixed-count Newton from the large-Mach asymptote).
fn mach_from_area_ratio(eps: f64) -> f64 {
    let mut mach = jpow(eps / jpow(A * B, K), 1.0 / (2.0 * K - 1.0));
    for _ in 0..NEWTON_STEPS {
        let e = area_ratio(mach);
        let slope = e * (-1.0 / mach + 2.0 * K * B * mach / (1.0 + B * mach * mach));
        if !(slope > 0.0) {
            break;
        }
        mach -= (e - eps) / slope;
    }
    mach
}

fn momentum(q: f64) -> f64 {
    momentum_scale() * f64::sqrt(1.0 - jpow(q, GM1G))
}

/// One motor's constants, worked out once for its throat and exit.
#[derive(Clone, Copy, Debug)]
pub struct Tailoff {
    eps: f64,
    throat_area: f64,
    /// P_e / P_c at full flow; NaN for eps <= 1 + 1e-9.
    q: f64,
    /// C_F,vac; NaN for eps <= 1 + 1e-9.
    cf_vac: f64,
    /// F_sep,stand, N; NaN for eps <= 1 + 1e-9.
    sep_thrust_stand: f64,
}

impl Tailoff {
    /// `throat` and `exit` in m, both positive.
    pub fn new(throat: f64, exit: f64) -> Self {
        let ratio = exit / throat;
        let eps = ratio * ratio;
        let mut t = Self {
            eps,
            throat_area: PI * pow2(throat / 2.0),
            q: f64::NAN,
            cf_vac: f64::NAN,
            sep_thrust_stand: f64::NAN,
        };
        if eps > 1.0 + 1e-9 {
            let mach = mach_from_area_ratio(eps);
            t.q = jpow(1.0 + B * mach * mach, PRESSURE_EXPONENT);
            t.cf_vac = momentum(t.q) + t.q * eps;
            t.sep_thrust_stand = t.separation_thrust(P_REF);
        }
        t
    }

    /// Eq. (22) at full flow, or eqs. (66) to (67) when separated; x = P_c / P_a.
    fn thrust_coefficient(&self, x: f64) -> f64 {
        let eps = self.eps;
        let pi_over_pa = (2.0 / 3.0) * jpow(1.0 / x, 0.2);
        if !(self.q * x < pi_over_pa) {
            return self.cf_vac - eps / x;
        }
        let qi = pi_over_pa / x;
        let throat_ratio = throat_pressure_ratio();
        let (ei, upstream) = if qi >= throat_ratio {
            // Separation cannot sit upstream of the throat.
            (1.0, momentum(throat_ratio) + throat_ratio)
        } else {
            let mi = f64::sqrt((jpow(qi, -GM1G) - 1.0) * 2.0 / (2.0 * B));
            let ei = area_ratio(mi);
            (ei, momentum(qi) + qi * ei)
        };
        let d = if ei <= eps / 1.604 + 0.377 {
            (ei - 1.0) / 2.4
        } else {
            (eps - ei) / 1.45
        };
        let e95 = ei + d;
        upstream + 0.55 * ((pi_over_pa + 0.95) / x) * d + 0.975 * (1.0 / x) * (eps - e95) - eps / x
    }

    /// The stand thrust at the chamber pressure whose full-flow exit pressure is psi times the ambient, N.
    fn separation_thrust(&self, ambient: f64) -> f64 {
        let chamber = PSI * ambient / self.q;
        ETA * chamber * self.throat_area * self.thrust_coefficient(chamber / P_REF)
    }

    /// (f, r): the pressure thrust's factor and the relief's, for one copy's curve thrust (N) at the flight's ambient
    /// pressure (Pa).
    pub fn fade(&self, thrust: f64, ambient: f64) -> (f64, f64) {
        if !(self.eps > 1.0 + 1e-9) {
            return (1.0, 1.0);
        }
        let flight = if ambient > 0.0 {
            self.separation_thrust(ambient)
        } else {
            0.0
        };
        (
            linear_factor(thrust, self.sep_thrust_stand),
            linear_factor(thrust, flight),
        )
    }
}

/// min(1, F / F_sep); 1 when F_sep is not positive and finite.
fn linear_factor(thrust: f64, sep_thrust: f64) -> f64 {
    if !(sep_thrust > 0.0 && sep_thrust < f64::INFINITY) || thrust >= sep_thrust {
        return 1.0;
    }
    if thrust > 0.0 {
        thrust / sep_thrust
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_main_burn_is_untouched_and_the_end_reaches_zero() {
        // An AeroTech C3.4T: 1.854 mm throat, 4.775 mm exit.
        let t = Tailoff::new(0.001854, 0.004775);
        assert!(t.sep_thrust_stand > 0.0);
        assert_eq!(t.fade(1e6, 101325.0), (1.0, 1.0));
        assert_eq!(t.fade(0.0, 101325.0), (0.0, 0.0));
        let (f, r) = t.fade(t.sep_thrust_stand / 2.0, 101325.0);
        assert_eq!(f, 0.5);
        assert!((0.0..=1.0).contains(&r));
    }

    #[test]
    fn an_exit_no_wider_than_the_throat_is_not_faded() {
        assert_eq!(Tailoff::new(0.005, 0.005).fade(0.1, 50000.0), (1.0, 1.0));
    }

    /// mmrocket-sim's own equation probe ("sep-linear") for every throat and exit its nozzle table publishes, at five
    /// shares of the stand separation thrust and five ambient pressures (goldens/mmrocket.mjs).
    #[test]
    fn matches_mmrocket_sims_probe() {
        let recorded: serde_json::Value =
            serde_json::from_str(include_str!("../../../tests/mmrocket/tailoff.json"))
                .expect("the probes");
        let probes = recorded["probes"].as_array().expect("probes");
        assert!(probes.len() > 2000);
        let mut worst = 0.0f64;
        for p in probes {
            let n = |i: usize| p[i].as_f64().expect("a number");
            let (f, r) = Tailoff::new(n(0), n(1)).fade(n(2), n(3));
            for (g, w) in [(f, n(4)), (r, n(5))] {
                worst = worst.max((g - w).abs());
                assert!((g - w).abs() <= 1e-12, "{p}: {g}, mmrocket-sim {w}");
            }
        }
        assert!(worst <= 1e-12, "{worst}");
    }

    #[test]
    fn no_ambient_leaves_the_relief_whole() {
        let t = Tailoff::new(0.001854, 0.004775);
        assert_eq!(t.fade(0.01, 0.0).1, 1.0);
    }
}
