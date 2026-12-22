//! RASAero II's atmosphere (its `ab` class), flown only to compare the rasaeroA aero model's flights with RASAero II's.
//!
//! From the pad's temperature and pressure it finds three equivalent altitudes: the density altitude (from the pad's
//! density by the gas law), the temperature altitude and the pressure altitude. At a height above the pad it reads
//! its density, temperature and pressure fits each at its own altitude plus that height, the speed of sound from the
//! temperature and the kinematic viscosity from the density altitude. The three do not follow from each other, so the
//! density, speed of sound and viscosity are handed to the flight as given values. The air is dry.
//!
//! RASAero II writes the troposphere's pressure constant three ways (6.87535e-6, 6.8753e-6 and 6.8735e-6 per foot),
//! and finds the pad's pressure altitude with the power 0.19026 where its fit's inverse is 1/5.2561. One constant and
//! the exact inverse are used here, so the pad's pressure reads back exactly; the pressure moves by at most 0.05%.
use crate::aero::atmosphere::{Atmosphere, GivenAir};

/// m per foot.
const FOOT: f64 = 0.3048;
/// Pa per psi.
const PSI: f64 = 6894.757293168361;
/// kg/m³ per slug/ft³.
const SLUG_PER_CUBIC_FOOT: f64 = 515.378818;
/// °R per K.
const RANKINE: f64 = 1.8;
/// Sea level: psi, slug/ft³ and °R.
const SEA_LEVEL_PRESSURE: f64 = 14.6958;
const SEA_LEVEL_DENSITY: f64 = 0.002378;
const SEA_LEVEL_TEMPERATURE: f64 = 518.69;
/// ft·lbf/(slug·°R).
const GAS_CONSTANT: f64 = 1716.4829;
/// 1/ft and the power: the troposphere's pressure fit.
const PRESSURE_LAPSE: f64 = 6.87535e-6;
const PRESSURE_POWER: f64 = 5.2561;

/// °R at a temperature altitude (ft).
fn temperature(x: f64) -> f64 {
    if x < 36000.0 {
        SEA_LEVEL_TEMPERATURE * (1.0 - x * 6.944e-6)
    } else if x <= 65800.0 {
        389.97
    } else if x < 105000.0 {
        389.97 + 0.000543852 * (x - 65800.0)
    } else if x < 155500.0 {
        411.289 + 0.001502594 * (x - 105000.0)
    } else if x <= 172000.0 {
        487.17
    } else if x < 200000.0 {
        487.17 - 0.0010775 * (x - 172000.0)
    } else if x < 262500.0 {
        457.0 - 0.00210928 * (x - 200000.0)
    } else if x <= 295000.0 {
        325.17
    } else if x < 300000.0 {
        325.17 + 0.001546 * (x - 295000.0)
    } else {
        332.9
    }
}

/// slug/ft³ at a density altitude (ft).
fn density(x: f64) -> f64 {
    if x <= 16000.0 {
        SEA_LEVEL_DENSITY * (1.0 - x * 2.5e-5)
    } else if x <= 36000.0 {
        SEA_LEVEL_DENSITY * libm::pow(1.0 - x * 6.944e-6, 4.2561)
    } else if x < 46000.0 {
        SEA_LEVEL_DENSITY * (0.3 - 1.1579e-5 * (x - 36000.0))
    } else {
        0.00046227 * libm::exp(-4.7823e-5 * (x - 45000.0))
    }
}

/// psi at a pressure altitude (ft).
fn pressure(x: f64) -> f64 {
    if x <= 36089.0 {
        SEA_LEVEL_PRESSURE * libm::pow(1.0 - PRESSURE_LAPSE * x, PRESSURE_POWER)
    } else if x <= 82021.0 {
        3.2824244964 * libm::exp(-4.80634e-5 * (x - 36089.24))
    } else if x <= 160000.0 {
        3.2824244964 * libm::exp(-4.80634e-5 * (x - 36089.24 - 0.128239654 * (x - 82021.0)))
    } else {
        3.2824244964 * libm::exp(-4.80634e-5 * (x - 46098.24))
    }
}

/// ft²/s at a density altitude (ft).
fn kinematic_viscosity(x: f64) -> f64 {
    if x <= 29500.0 {
        0.00015723 + 5.7908e-9 * x
    } else if x < 80000.0 {
        8.2492e-5 * libm::pow(10.0, 2.0265e-5 * x)
    } else if x < 146000.0 {
        7.4809e-5 * libm::pow(10.0, 2.0971e-5 * x)
    } else {
        0.00039234 * libm::pow(10.0, 1.6057e-5 * x)
    }
}

/// RASAero II's air over a launch site.
#[derive(Clone, Debug, PartialEq)]
pub struct RasaeroAir {
    /// m above sea level.
    site: f64,
    /// ft.
    density_altitude: f64,
    temperature_altitude: f64,
    pressure_altitude: f64,
}

impl RasaeroAir {
    /// The air over a site (m above sea level) from the pad's temperature (K) and pressure (Pa).
    pub fn new(site: f64, pad_temperature: f64, pad_pressure: f64) -> Result<Self, &'static str> {
        if !site.is_finite() {
            return Err("The launch altitude must be a number");
        }
        if !(pad_temperature > 0.0) || !pad_temperature.is_finite() {
            return Err("Temperature must be positive (Kelvin)");
        }
        if !(pad_pressure > 0.0) || !pad_pressure.is_finite() {
            return Err("Pressure must be positive (Pascals)");
        }
        let t = pad_temperature * RANKINE;
        let p = pad_pressure / PSI;
        let rho = p * 144.0 / (GAS_CONSTANT * t);
        Ok(Self {
            site,
            density_altitude: (rho / SEA_LEVEL_DENSITY - 1.0) * -40000.0,
            temperature_altitude: (t / SEA_LEVEL_TEMPERATURE - 1.0) * -144000.0,
            pressure_altitude: (libm::pow(p / SEA_LEVEL_PRESSURE, 1.0 / PRESSURE_POWER) - 1.0)
                / -PRESSURE_LAPSE,
        })
    }

    /// K: RASAero II's standard temperature at a site (m above sea level), for a pad given none.
    pub fn standard_temperature(site: f64) -> f64 {
        temperature(site / FOOT) / RANKINE
    }

    /// Pa: RASAero II's standard pressure at a site (m above sea level), for a pad given none.
    pub fn standard_pressure(site: f64) -> f64 {
        pressure(site / FOOT) * PSI
    }

    /// The air at an altitude (m above sea level).
    pub fn conditions(&self, altitude: f64) -> Atmosphere {
        let h = (altitude - self.site) / FOOT;
        let t = temperature(self.temperature_altitude + h);
        let at_density = self.density_altitude + h;
        Atmosphere {
            temperature: t / RANKINE,
            pressure: pressure(self.pressure_altitude + h) * PSI,
            relative_humidity: 0.0,
            given: Some(GivenAir {
                density: density(at_density) * SLUG_PER_CUBIC_FOOT,
                mach_speed: libm::sqrt(2403.07606 * t) * FOOT,
                kinematic_viscosity: kinematic_viscosity(at_density) * FOOT * FOOT,
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RASAero II's own values (the Python port of its `ab` class): the pad, then (m above the pad, kg/m³, m/s, m²/s,
    /// Pa) up to 30 km.
    type Rows = [(f64, f64, f64, f64, f64); 6];

    const STANDARD_PAD: (f64, f64, f64, Rows) = (
        0.0,
        288.16111246744794,
        101323.97304011979,
        [
            (
                0.0,
                1.224996740840856,
                340.29271728515624,
                1.4617225783132017e-05,
                101323.97304011979,
            ),
            (
                1524.0,
                1.0718003906385605,
                334.33304384765626,
                1.730713941718452e-05,
                84310.54975250148,
            ),
            (
                6096.0,
                0.6481620162190772,
                315.7799065429688,
                2.5376883023176344e-05,
                46573.086850746484,
            ),
            (
                12192.0,
                0.3106417581243962,
                295.06271528320315,
                4.959312353163958e-05,
                18753.477020560596,
            ),
            (
                18288.0,
                0.11617002253320811,
                295.06271528320315,
                0.00012610184705100954,
                7171.473624727576,
            ),
            (
                30480.0,
                0.017152377525632395,
                302.01730473632813,
                0.0008699147838234902,
                1171.6244363268063,
            ),
        ],
    );

    /// Qu8k's pad: 3,750 ft at 80°F.
    const HOT_PAD: (f64, f64, f64, Rows) = (
        1143.0,
        299.82777913411456,
        88325.66409870499,
        [
            (
                0.0,
                1.0262971943184114,
                347.112580078125,
                1.8106112996824085e-05,
                88328.88602164968,
            ),
            (
                1524.0,
                0.8731009641120979,
                341.2720435546875,
                2.0796026630876587e-05,
                73134.44207225095,
            ),
            (
                6096.0,
                0.5156866921707974,
                323.1175795898438,
                2.8865770236868412e-05,
                39708.13892016946,
            ),
            (
                12192.0,
                0.22171149096479342,
                297.19147836914067,
                6.711854484580457e-05,
                15660.496747186548,
            ),
            (
                18288.0,
                0.08519280480896674,
                295.06271528320315,
                0.0001706642488834262,
                5988.694615823344,
            ),
            (
                30480.0,
                0.01257857599241169,
                300.84312524414065,
                0.0011898064178341627,
                1001.2678291235056,
            ),
        ],
    );

    fn close(got: f64, want: f64, limit: f64) -> bool {
        (got / want - 1.0).abs() <= limit
    }

    #[test]
    fn the_air_is_rasaeros_from_a_standard_pad_and_a_hot_one() {
        for (site, t, p, rows) in [STANDARD_PAD, HOT_PAD] {
            let air = RasaeroAir::new(site, t, p).expect("the air");
            for (h, rho, a, nu, pressure) in rows {
                let c = air.conditions(site + h);
                let g = c.given.expect("given air");
                // RASAero II works in single precision.
                assert!(
                    close(g.density, rho, 2e-5),
                    "density at {h} m: {} vs {rho}",
                    g.density
                );
                assert!(close(g.mach_speed, a, 2e-6), "speed of sound at {h} m");
                assert!(close(g.kinematic_viscosity, nu, 2e-5), "viscosity at {h} m");
                // One troposphere pressure constant where RASAero II writes three: within 0.05%.
                assert!(
                    close(c.pressure, pressure, 5e-4),
                    "pressure at {h} m: {} vs {pressure}",
                    c.pressure
                );
                assert_eq!(
                    (c.density(), c.mach_speed(), c.kinematic_viscosity()),
                    (g.density, g.mach_speed, g.kinematic_viscosity)
                );
            }
        }
    }

    #[test]
    fn a_hot_pad_thins_the_whole_column() {
        let standard = RasaeroAir::new(
            1143.0,
            RasaeroAir::standard_temperature(1143.0),
            RasaeroAir::standard_pressure(1143.0),
        )
        .expect("the air");
        let hot = RasaeroAir::new(HOT_PAD.0, HOT_PAD.1, HOT_PAD.2).expect("the air");
        for h in [0.0, 3000.0, 10000.0, 20000.0, 30000.0] {
            let (s, w) = (standard.conditions(1143.0 + h), hot.conditions(1143.0 + h));
            assert!(w.density() < s.density() * 0.95, "at {h} m");
        }
    }

    #[test]
    fn the_standard_pad_reads_back_and_bad_pads_are_refused() {
        let site = 1500.0;
        let air = RasaeroAir::new(
            site,
            RasaeroAir::standard_temperature(site),
            RasaeroAir::standard_pressure(site),
        )
        .expect("the air");
        let c = air.conditions(site);
        assert!(close(
            c.pressure,
            RasaeroAir::standard_pressure(site),
            1e-12
        ));
        assert!(close(
            c.temperature,
            RasaeroAir::standard_temperature(site),
            1e-4
        ));
        assert!(RasaeroAir::new(0.0, 0.0, 1e5).is_err());
        assert!(RasaeroAir::new(0.0, 288.0, -1.0).is_err());
        assert!(RasaeroAir::new(f64::NAN, 288.0, 1e5).is_err());
    }
}
