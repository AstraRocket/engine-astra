//! FlightConditions, as far as the non-axial terms read it: a fresh object (Mach 0.3, zero angle of attack, zero roll
//! angle) moved by its setters, which ignore a value MathUtil.equals to the current one.
use super::atmosphere::Atmosphere;
use super::math::{clamp, equals, jmax, mmax, safe_sqrt};
use core::f64::consts::PI;

/// FlightConditions.MIN_BETA.
const MIN_BETA: f64 = 0.25;

#[derive(Clone, Copy, Debug)]
pub struct Conditions {
    pub ref_length: f64,
    pub ref_area: f64,
    pub mach: f64,
    pub beta: f64,
    pub aoa: f64,
    pub sin_aoa: f64,
    pub sinc_aoa: f64,
    pub theta: f64,
    /// rad/s.
    pub roll_rate: f64,
    /// rad/s, in rocket coordinates.
    pub pitch_rate: f64,
    pub yaw_rate: f64,
    pub atmosphere: Atmosphere,
    /// Whether the thrusting nozzles' exit areas apply (setThrustingNozzleExitAreas): power-on base drag.
    pub thrusting: bool,
}

/// FlightConditions.calculateBeta.
fn calculate_beta(mach: f64) -> f64 {
    if mach < 1.0 {
        mmax(MIN_BETA, safe_sqrt(1.0 - mach * mach))
    } else {
        mmax(MIN_BETA, safe_sqrt(mach * mach - 1.0))
    }
}

impl Conditions {
    /// `new FlightConditions(config)`: the reference length and area come from the configuration.
    pub fn new(ref_length: f64, ref_area: f64) -> Self {
        Self {
            ref_length,
            ref_area,
            mach: 0.3,
            beta: calculate_beta(0.3),
            aoa: 0.0,
            sin_aoa: 0.0,
            sinc_aoa: 1.0,
            theta: 0.0,
            roll_rate: 0.0,
            pitch_rate: 0.0,
            yaw_rate: 0.0,
            atmosphere: Atmosphere::default(),
            thrusting: false,
        }
    }

    pub fn set_roll_rate(&mut self, rate: f64) {
        if equals(self.roll_rate, rate) {
            return;
        }
        self.roll_rate = rate;
    }

    pub fn set_pitch_rate(&mut self, rate: f64) {
        if equals(self.pitch_rate, rate) {
            return;
        }
        self.pitch_rate = rate;
    }

    pub fn set_yaw_rate(&mut self, rate: f64) {
        if equals(self.yaw_rate, rate) {
            return;
        }
        self.yaw_rate = rate;
    }

    /// setVelocity: the Mach number at the current speed of sound.
    pub fn set_velocity(&mut self, velocity: f64) {
        self.set_mach(velocity / self.atmosphere.mach_speed());
    }

    /// setAtmosphericConditions: conditions equal to the current ones within tolerance are not taken.
    pub fn set_atmosphere(&mut self, atmosphere: Atmosphere) {
        if self.atmosphere.approximately(&atmosphere) {
            return;
        }
        self.atmosphere = atmosphere;
    }

    /// getVelocity: m/s from the Mach number and the speed of sound.
    pub fn velocity(&self) -> f64 {
        self.mach * self.atmosphere.mach_speed()
    }

    pub fn set_mach(&mut self, mach: f64) {
        let mach = jmax(mach, 0.0);
        if equals(self.mach, mach) {
            return;
        }
        self.mach = mach;
        self.beta = calculate_beta(mach);
    }

    pub fn set_aoa(&mut self, aoa: f64) {
        let aoa = clamp(aoa, 0.0, PI);
        if equals(self.aoa, aoa) {
            return;
        }
        self.aoa = aoa;
        if aoa < 0.001 {
            self.sin_aoa = aoa;
            self.sinc_aoa = 1.0;
        } else {
            self.sin_aoa = libm::sin(aoa);
            self.sinc_aoa = self.sin_aoa / aoa;
        }
    }

    /// setAOA(aoa, sinAOA): the sine given, both clamped.
    pub fn set_aoa_sin(&mut self, aoa: f64, sin_aoa: f64) {
        let aoa = clamp(aoa, 0.0, PI);
        let sin_aoa = clamp(sin_aoa, 0.0, 1.0);
        if equals(self.aoa, aoa) {
            return;
        }
        self.aoa = aoa;
        self.sin_aoa = sin_aoa;
        self.sinc_aoa = if aoa < 0.001 { 1.0 } else { sin_aoa / aoa };
    }

    pub fn set_theta(&mut self, theta: f64) {
        if equals(self.theta, theta) {
            return;
        }
        self.theta = theta;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_at_mach_point_three_with_its_beta() {
        let c = Conditions::new(0.05, 0.002);
        assert_eq!(c.mach, 0.3);
        assert_eq!(c.beta.to_bits(), libm::sqrt(1.0 - 0.3 * 0.3).to_bits());
        assert_eq!((c.aoa, c.sin_aoa, c.sinc_aoa), (0.0, 0.0, 1.0));
    }

    #[test]
    fn setters_ignore_a_value_within_tolerance() {
        let mut c = Conditions::new(0.05, 0.002);
        c.set_mach(0.3 * (1.0 + 1e-10));
        assert_eq!(c.mach, 0.3);
        c.set_mach(2.0);
        assert_eq!(c.beta.to_bits(), libm::sqrt(3.0).to_bits());
        c.set_mach(1.0);
        assert_eq!(c.beta, 0.25);
    }

    #[test]
    fn small_angles_use_the_angle_as_its_sine() {
        let mut c = Conditions::new(0.05, 0.002);
        c.set_aoa(0.0005);
        assert_eq!((c.sin_aoa, c.sinc_aoa), (0.0005, 1.0));
        c.set_aoa(0.1);
        assert_eq!(c.sin_aoa.to_bits(), libm::sin(0.1).to_bits());
        c.set_aoa(5.0);
        assert_eq!(c.aoa, PI);
    }
}
