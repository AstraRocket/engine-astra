//! models/atmosphere: AtmosphericConditions (density, speed of sound, kinematic viscosity) and the standard
//! ExtendedISAModel as InterpolatingAtmosphericModel samples it, every 500 m.
use super::math::clamp;
use std::sync::OnceLock;

/// AtmosphericConditions.R: the dry-air gas constant.
const R: f64 = 287.053;
const EPSILON: f64 = 0.622;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Atmosphere {
    /// K.
    pub temperature: f64,
    /// Pa.
    pub pressure: f64,
    pub relative_humidity: f64,
    /// The air's density, speed of sound and kinematic viscosity when an atmosphere gives them itself rather than
    /// from its temperature and pressure: RASAero II's, whose fits do not follow from each other. None for every other.
    pub given: Option<GivenAir>,
}

/// Air values an atmosphere states outright: kg/m³, m/s and m²/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GivenAir {
    pub density: f64,
    pub mach_speed: f64,
    pub kinematic_viscosity: f64,
}

impl Default for Atmosphere {
    /// `new AtmosphericConditions()`: 20 °C at standard pressure, dry.
    fn default() -> Self {
        Self {
            temperature: 293.15,
            pressure: 101325.0,
            relative_humidity: 0.0,
            given: None,
        }
    }
}

impl Atmosphere {
    fn vapor_pressure_saturation(&self) -> f64 {
        611.3 * libm::exp(19.854 - 5423.0 / self.temperature)
    }

    fn gas_constant(&self) -> f64 {
        if self.relative_humidity > 0.0 {
            let numerator = EPSILON * self.relative_humidity * self.vapor_pressure_saturation();
            let denominator = self.pressure
                - self.relative_humidity * self.vapor_pressure_saturation() * (1.0 - EPSILON);
            let scaling_factor = 1.0 / EPSILON - 1.0;
            R * (1.0 + numerator * scaling_factor / denominator)
        } else {
            R
        }
    }

    pub fn density(&self) -> f64 {
        if let Some(g) = self.given {
            return g.density;
        }
        self.pressure / (self.gas_constant() * self.temperature)
    }

    pub fn mach_speed(&self) -> f64 {
        if let Some(g) = self.given {
            return g.mach_speed;
        }
        165.77 + 0.606 * self.temperature
    }

    pub fn kinematic_viscosity(&self) -> f64 {
        if let Some(g) = self.given {
            return g.kinematic_viscosity;
        }
        let v = 3.7291e-06 + 4.9944e-08 * self.temperature;
        v / self.density()
    }

    /// AtmosphericConditions.equals: every field within MathUtil.equals.
    pub fn approximately(&self, o: &Atmosphere) -> bool {
        use super::math::equals;
        let given = match (self.given, o.given) {
            (None, None) => true,
            (Some(a), Some(b)) => {
                equals(a.density, b.density)
                    && equals(a.mach_speed, b.mach_speed)
                    && equals(a.kinematic_viscosity, b.kinematic_viscosity)
            }
            _ => false,
        };
        equals(self.pressure, o.pressure)
            && equals(self.temperature, o.temperature)
            && equals(self.relative_humidity, o.relative_humidity)
            && given
    }
}

const G: f64 = 9.80665;
const ISA_EARTH_RADIUS: f64 = 6356766.0;
const STANDARD_LAYERS: [f64; 8] = [
    0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0,
];
const STANDARD_TEMPERATURES: [f64; 8] = [
    288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65, 186.95,
];
const DELTA: f64 = 500.0;

fn geometric_to_geopotential(altitude: f64) -> f64 {
    ISA_EARTH_RADIUS * altitude / (ISA_EARTH_RADIUS + altitude)
}

fn geopotential_to_geometric(altitude: f64) -> f64 {
    ISA_EARTH_RADIUS * altitude / (ISA_EARTH_RADIUS - altitude)
}

/// ExtendedISAModel.calculatePressure.
fn calculate_pressure(alt1: f64, temp1: f64, alt2: f64, temp2: f64, press2: f64) -> f64 {
    let temp_rate = (temp2 - temp1) / (alt2 - alt1);
    if temp_rate.abs() > 0.000001 {
        press2
            / libm::pow(
                1.0 + (alt2 - alt1) * temp_rate / temp1,
                -G / (temp_rate * R),
            )
    } else {
        press2 / libm::exp(-(alt2 - alt1) * G / (R * temp1))
    }
}

/// `new ExtendedISAModel()`: the standard layers from sea level at 288.15 K and 101325 Pa.
struct Isa {
    layer: [f64; 8],
    base_temperature: [f64; 8],
    base_pressure: [f64; 8],
}

impl Isa {
    fn standard() -> Self {
        let mut isa = Isa {
            layer: STANDARD_LAYERS,
            base_temperature: STANDARD_TEMPERATURES,
            base_pressure: [0.0; 8],
        };
        isa.base_pressure[0] = 101325.0;
        for i in 1..8 {
            let sample = geopotential_to_geometric(isa.layer[i] - 1.0);
            isa.base_pressure[i] = isa.exact(sample).pressure;
        }
        isa
    }

    /// ExtendedISAModel.getExactConditions.
    fn exact(&self, altitude: f64) -> Atmosphere {
        let mut geopotential = geometric_to_geopotential(altitude);
        geopotential = clamp(geopotential, self.layer[0], self.layer[7]);
        let mut start = 0;
        while start < 7 {
            if self.layer[start + 1] > geopotential {
                break;
            }
            start += 1;
        }
        let alt_diff = geopotential - self.layer[start];
        let start_temp = self.base_temperature[start];
        let temp_rate = (self.base_temperature[start + 1] - start_temp)
            / (self.layer[start + 1] - self.layer[start]);
        let temp = start_temp + alt_diff * temp_rate;
        let start_press = self.base_pressure[start];
        let press = calculate_pressure(
            geopotential,
            temp,
            self.layer[start],
            start_temp,
            start_press,
        );
        Atmosphere {
            temperature: temp,
            pressure: press,
            relative_humidity: 0.0,
            given: None,
        }
    }
}

/// InterpolatingAtmosphericModel's levels for the standard model.
fn levels() -> &'static Vec<Atmosphere> {
    static LEVELS: OnceLock<Vec<Atmosphere>> = OnceLock::new();
    LEVELS.get_or_init(|| {
        let isa = Isa::standard();
        let max = geopotential_to_geometric(isa.layer[7]);
        let size = libm::ceil(max / DELTA) as usize;
        (0..size).map(|i| isa.exact(i as f64 * DELTA)).collect()
    })
}

/// InterpolatingAtmosphericModel.getConditions on the standard ExtendedISAModel.
pub fn standard_atmosphere(altitude: f64) -> Atmosphere {
    let levels = levels();
    if altitude <= 0.0 {
        return levels[0];
    }
    let max_index = levels.len() - 1;
    if altitude >= DELTA * max_index as f64 {
        return levels[max_index];
    }
    let lower_index = libm::floor(altitude / DELTA) as usize;
    let fraction = (altitude - lower_index as f64 * DELTA) / DELTA;
    let lower = levels[lower_index];
    let upper = levels[lower_index + 1];
    let interpolate = |a: f64, b: f64| a + (b - a) * fraction;
    Atmosphere {
        temperature: interpolate(lower.temperature, upper.temperature),
        pressure: interpolate(lower.pressure, upper.pressure),
        relative_humidity: interpolate(lower.relative_humidity, upper.relative_humidity),
        given: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sea_level_is_the_standard_day() {
        let a = standard_atmosphere(0.0);
        assert_eq!((a.temperature, a.pressure), (288.15, 101325.0));
        assert!((a.density() - 1.225).abs() < 1e-3);
    }

    #[test]
    fn the_troposphere_cools_at_six_and_a_half_degrees_a_kilometer() {
        let a = standard_atmosphere(1000.0);
        assert!((a.temperature - 281.65).abs() < 0.05);
        assert!((a.pressure - 89875.0).abs() < 20.0);
        // Between levels the values are interpolated linearly.
        let mid = standard_atmosphere(1250.0);
        let (lo, hi) = (standard_atmosphere(1000.0), standard_atmosphere(1500.0));
        assert!((mid.temperature - (lo.temperature + hi.temperature) / 2.0).abs() < 1e-9);
    }

    #[test]
    fn the_default_conditions_are_twenty_degrees() {
        let a = Atmosphere::default();
        assert_eq!(a.mach_speed(), 165.77 + 0.606 * 293.15);
        assert!(a.kinematic_viscosity() > 1.4e-5 && a.kinematic_viscosity() < 1.6e-5);
        assert!(a.approximately(&Atmosphere::default()));
    }
}
