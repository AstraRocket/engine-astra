//! TumbleDetector: the angle of attack low-pass filtered over the rocket's own pitch period.
use crate::aero::math::clamp;
use core::f64::consts::PI;

/// TumbleDetector.
#[derive(Clone, Copy, Debug)]
pub struct Tumble {
    filtered_aoa: f64,
    last_time: f64,
}

impl Default for Tumble {
    fn default() -> Self {
        Self {
            filtered_aoa: 0.0,
            last_time: f64::NAN,
        }
    }
}

impl Tumble {
    /// update: the angle of attack low-pass filtered over the rocket's own pitch period; true once tumbling.
    pub fn update(
        &mut self,
        time: f64,
        guide_cleared: bool,
        aoa: f64,
        air_speed: f64,
        air_density: f64,
        natural_frequency: f64,
    ) -> bool {
        let dt = if self.last_time.is_nan() {
            0.0
        } else {
            time - self.last_time
        };
        self.last_time = time;
        let dynamic_pressure = 0.5 * air_density * air_speed * air_speed;
        if dt <= 0.0
            || !guide_cleared
            || aoa.is_nan()
            || dynamic_pressure.is_nan()
            || dynamic_pressure < 1.0
        {
            return self.is_tumbling();
        }
        let alpha = 1.0 - libm::exp(-dt / Self::time_constant(natural_frequency));
        self.filtered_aoa += alpha * (aoa - self.filtered_aoa);
        self.is_tumbling()
    }

    pub fn is_tumbling(&self) -> bool {
        self.filtered_aoa > 60.0 * PI / 180.0
    }

    fn time_constant(natural_frequency: f64) -> f64 {
        if natural_frequency.is_nan() || natural_frequency <= 0.0 {
            return 0.05;
        }
        clamp(2.0 * 2.0 * PI / natural_frequency, 0.05, 2.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tumble_filter_needs_time_airflow_and_a_cleared_guide() {
        let mut t = Tumble::default();
        assert!(!t.update(0.0, true, 1.5, 50.0, 1.2, 10.0));
        // On the guide nothing accumulates.
        assert!(!t.update(1.0, false, 1.5, 50.0, 1.2, 10.0));
        // Sustained, a large angle trips it; the time constant is two pitch periods.
        for i in 2..200 {
            t.update(f64::from(i) * 0.05, true, 1.5, 50.0, 1.2, 10.0);
        }
        assert!(t.is_tumbling());
        let mut slow = Tumble::default();
        slow.update(0.0, true, 1.5, 0.5, 1.2, 10.0);
        assert!(!slow.update(5.0, true, 1.5, 0.5, 1.2, 10.0));
        assert_eq!(Tumble::time_constant(f64::NAN), 0.05);
        assert_eq!(Tumble::time_constant(0.001), 2.0);
    }
}
