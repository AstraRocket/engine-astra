//! ThrustCurveMotor: a motor's thrust, mass and CG along its curve, and the mass flow the jet damping reads.
use crate::aero::math::jmax;
use crate::layout::MotorEntry;
use crate::sim::mass::Coord;

/// ThrustCurveMotor's snap: a pseudo index this close to a sample is the sample.
const SNAP: f64 = 0.0001;

/// AbstractSimulationStepper.MASS_RATE_TIME_DELTA: the half-width of the mass curve's central difference (s).
const MASS_RATE_TIME_DELTA: f64 = 1.0e-4;

/// A ThrustCurveMotor's samples: time, thrust, and the CG points (x from the motor's front, and mass).
#[derive(Clone, Copy, Debug)]
pub struct Curve<'a> {
    time: &'a [f64],
    thrust: &'a [f64],
    cg_x: &'a [f64],
    mass: &'a [f64],
}

impl<'a> Curve<'a> {
    pub fn new(time: &'a [f64], thrust: &'a [f64], cg_x: &'a [f64], mass: &'a [f64]) -> Self {
        Self {
            time,
            thrust,
            cg_x,
            mass,
        }
    }

    /// A motor's curve out of the pool.
    pub fn of(pool: &'a [f64], m: &MotorEntry) -> Self {
        let n = m.point_count as usize;
        let at = m.curve_offset as usize;
        Self::new(
            &pool[at..at + n],
            &pool[at + n..at + 2 * n],
            &pool[at + 2 * n..at + 3 * n],
            &pool[at + 3 * n..at + 4 * n],
        )
    }

    pub fn time_points(&self) -> &'a [f64] {
        self.time
    }

    fn cg(&self, i: usize) -> Coord {
        Coord::new(self.cg_x[i], 0.0, 0.0, self.mass[i])
    }

    /// getPseudoIndex: the sample at or before the time, plus the fraction to the next; NaN before ignition.
    pub fn pseudo_index(&self, motor_time: f64) -> f64 {
        if self.time.is_empty() || 0.0 > motor_time {
            return f64::NAN;
        }
        let lower = self.index(motor_time);
        lower as f64 + self.index_fraction(motor_time, lower)
    }

    fn index(&self, motor_time: f64) -> usize {
        let mut lower = 0;
        let mut upper = 0;
        while upper < self.time.len() && motor_time >= self.time[upper] {
            lower = upper;
            upper += 1;
        }
        lower
    }

    fn index_fraction(&self, motor_time: f64, index: usize) -> f64 {
        let upper = index + 1;
        if upper == self.time.len() {
            return 0.0;
        }
        let lower_time = self.time[index];
        let upper_time = self.time[upper];
        let time_fraction = motor_time - lower_time;
        let index_fraction = time_fraction / (upper_time - lower_time);
        if SNAP > index_fraction {
            0.0
        } else if (1.0 - SNAP) < index_fraction {
            1.0
        } else {
            index_fraction
        }
    }

    /// Java's `(int)` of a pseudo index: truncation, and 0 for NaN.
    fn truncate(pseudo_index: f64) -> usize {
        pseudo_index as usize
    }

    /// interpolateAtIndex.
    fn interpolate_at_index(values: &[f64], pseudo_index: f64) -> f64 {
        let lower_index = Self::truncate(pseudo_index);
        let upper_index = lower_index + 1;
        let lower_frac = pseudo_index - lower_index as f64;
        let upper_frac = 1.0 - lower_frac;
        if SNAP > lower_frac {
            return values[lower_index];
        } else if SNAP > upper_frac {
            return values[upper_index];
        }
        let lower_value = values[lower_index];
        let upper_value = values[upper_index];
        lower_value * upper_frac + upper_value * lower_frac
    }

    /// interpolateCenterOfMassAtIndex.
    fn center_of_mass_at_index(&self, pseudo_index: f64) -> Coord {
        let upper_frac = pseudo_index % 1.0;
        let lower_frac = 1.0 - upper_frac;
        let lower_index = Self::truncate(pseudo_index);
        let upper_index = lower_index + 1;
        if SNAP > (1.0 - lower_frac) {
            return self.cg(Self::truncate(pseudo_index));
        } else if SNAP > upper_frac {
            return self.cg(upper_index);
        }
        let lower_value = self.cg(lower_index).multiply(lower_frac);
        let upper_value = self.cg(upper_index).multiply(upper_frac);
        lower_value.plus(upper_value)
    }

    /// getThrust (N).
    pub fn thrust(&self, motor_time: f64) -> f64 {
        Self::interpolate_at_index(self.thrust, self.pseudo_index(motor_time))
    }

    /// getTotalMass (kg).
    pub fn total_mass(&self, motor_time: f64) -> f64 {
        self.center_of_mass_at_index(self.pseudo_index(motor_time))
            .w
    }

    /// getCMx (m from the motor's front).
    pub fn cm_x(&self, motor_time: f64) -> f64 {
        self.center_of_mass_at_index(self.pseudo_index(motor_time))
            .x
    }

    /// getBurnTime: the curve's last time, which schedules the burnout.
    pub fn burn_time(&self) -> f64 {
        self.time[self.time.len() - 1]
    }
}

/// computeMassExpulsionRate: the mass curve's central difference, clamped to the start of the burn.
pub fn mass_expulsion_rate(curve: &Curve, motor_time: f64) -> f64 {
    let t0 = jmax(motor_time - MASS_RATE_TIME_DELTA, 0.0);
    let t1 = motor_time + MASS_RATE_TIME_DELTA;
    (curve.total_mass(t0) - curve.total_mass(t1)) / (t1 - t0)
}

#[cfg(test)]
mod tests {
    use super::super::fixture::curve;
    use super::*;

    #[test]
    fn the_pseudo_index_snaps_to_samples_and_is_nan_before_ignition() {
        let c = curve();
        assert_eq!(c.pseudo_index(0.0), 0.0);
        assert_eq!(c.pseudo_index(0.3), 1.0 + (0.3 - 0.1) / (0.5 - 0.1));
        // Within a ten-thousandth of the interval of a sample, the sample itself.
        assert_eq!(c.pseudo_index(0.1 + 0.4 * 0.00005), 1.0);
        assert_eq!(c.pseudo_index(0.5 - 0.4 * 0.00005), 2.0);
        // At and past the end, the last sample.
        assert_eq!(c.pseudo_index(1.0), 3.0);
        assert_eq!(c.pseudo_index(7.0), 3.0);
        assert_eq!(c.pseudo_index(f64::MAX), 3.0);
        assert!(c.pseudo_index(-1e-12).is_nan());
        assert!(c.thrust(-1.0).is_nan());
        assert!(c.total_mass(-1.0).is_nan());
    }

    #[test]
    fn thrust_interpolates_as_interpolate_at_index_does() {
        let c = curve();
        assert_eq!(c.thrust(0.0), 0.0);
        assert_eq!(c.thrust(0.1), 20.0);
        let p: f64 = 1.0 + (0.3 - 0.1) / (0.5 - 0.1);
        let lower_frac = p - 1.0;
        assert_eq!(c.thrust(0.3), 20.0 * (1.0 - lower_frac) + 10.0 * lower_frac);
        assert_eq!(c.thrust(0.05), 0.0 * 0.5 + 20.0 * (0.05 / 0.1));
        assert_eq!(c.thrust(2.0), 0.0);
    }

    #[test]
    fn mass_and_cg_interpolate_through_coordinates() {
        let c = curve();
        assert_eq!(c.total_mass(0.0), 0.08);
        assert_eq!(c.total_mass(5.0), 0.04);
        assert_eq!(c.cm_x(5.0), 0.07);
        // interpolateCenterOfMassAtIndex: the fraction from `% 1`, each point scaled and the two added.
        let p: f64 = 2.0 + (0.75 - 0.5) / (1.0 - 0.5);
        let upper = p % 1.0;
        let lower = 1.0 - upper;
        assert_eq!(c.total_mass(0.75), 0.05 * lower + 0.04 * upper);
        assert_eq!(c.cm_x(0.75), 0.06 * lower + 0.07 * upper);
        assert_eq!(c.burn_time(), 1.0);
    }

    #[test]
    fn the_mass_flow_is_a_central_difference_clamped_at_ignition() {
        let c = curve();
        let at =
            |t: f64| (c.total_mass(t - 1e-4) - c.total_mass(t + 1e-4)) / ((t + 1e-4) - (t - 1e-4));
        assert_eq!(mass_expulsion_rate(&c, 0.3), at(0.3));
        assert_eq!(
            mass_expulsion_rate(&c, 0.0),
            (c.total_mass(0.0) - c.total_mass(1e-4)) / 1e-4
        );
    }
}
