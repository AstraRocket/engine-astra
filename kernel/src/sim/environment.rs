//! The flight environment the simulation reads: the atmosphere (ExtendedISAModel with launch-site conditions and
//! humidity, and the facade's AtmosphereProfile of forecast levels), gravity (WGSGravityModel, ConstantGravityModel)
//! and wind (PinkNoiseWindModel, MultiLevelPinkNoiseWindModel) with java.util.Random's generator, so a seed gives the
//! same gusts OpenRocket draws.
use crate::aero::atmosphere::Atmosphere;
use crate::aero::math::{clamp, pow2, reduce_2pi};
use crate::sim::rasaero_air::RasaeroAir;
use core::f64::consts::PI;

/// AtmosphericConditions.R.
const R: f64 = 287.053;
const G: f64 = 9.80665;
const ISA_EARTH_RADIUS: f64 = 6356766.0;
const STANDARD_LAYERS: [f64; 8] = [
    0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0,
];
const STANDARD_TEMPERATURES: [f64; 8] = [
    288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65, 186.95,
];
/// InterpolatingAtmosphericModel.DELTA.
const DELTA: f64 = 500.0;

pub const STANDARD_TEMPERATURE: f64 = 288.15;
pub const STANDARD_PRESSURE: f64 = 101325.0;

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

/// ExtendedISAModel, sampled every 500 m as InterpolatingAtmosphericModel does.
#[derive(Clone)]
pub struct ExtendedIsa {
    layer: Vec<f64>,
    base_temperature: Vec<f64>,
    base_pressure: Vec<f64>,
    base_humidity: Vec<f64>,
    levels: Vec<Atmosphere>,
}

impl ExtendedIsa {
    /// `new ExtendedISAModel(altitude, temperature, pressure, relativeHumidity)`: conditions given at a site altitude.
    pub fn new(
        altitude: f64,
        temperature: f64,
        pressure: f64,
        relative_humidity: f64,
    ) -> Result<Self, &'static str> {
        let geopotential = geometric_to_geopotential(altitude);
        if geopotential >= STANDARD_LAYERS[1] {
            return Err("Too high first altitude");
        }
        if temperature <= 0.0 {
            return Err("Temperature must be positive (Kelvin)");
        }
        if pressure <= 0.0 {
            return Err("Pressure must be positive (Pascals)");
        }
        if !(0.0..=1.0).contains(&relative_humidity) {
            return Err("Relative humidity must be between 0 and 1");
        }
        let mut m;
        if altitude > 0.0 {
            let n = STANDARD_LAYERS.len() + 1;
            m = Self {
                layer: vec![0.0; n],
                base_temperature: vec![0.0; n],
                base_pressure: vec![0.0; n],
                base_humidity: vec![0.0; n],
                levels: vec![],
            };
            let layer1_alt = STANDARD_LAYERS[1];
            let layer1_temp = STANDARD_TEMPERATURES[1];
            let temp_rate = (layer1_temp - temperature) / (layer1_alt - geopotential);
            let sea_level_temp = temperature - temp_rate * geopotential;
            m.layer[0] = 0.0;
            m.layer[1] = geopotential;
            m.base_temperature[0] = sea_level_temp;
            m.base_temperature[1] = temperature;
            m.base_pressure[0] =
                calculate_pressure(0.0, sea_level_temp, geopotential, temperature, pressure);
            m.base_pressure[1] = pressure;
            m.base_humidity[0] = relative_humidity;
            m.base_humidity[1] = relative_humidity;
            for i in 2..n {
                m.layer[i] = STANDARD_LAYERS[i - 1];
                m.base_temperature[i] = STANDARD_TEMPERATURES[i - 1];
            }
        } else {
            m = Self {
                layer: STANDARD_LAYERS.to_vec(),
                base_temperature: STANDARD_TEMPERATURES.to_vec(),
                base_pressure: vec![0.0; STANDARD_LAYERS.len()],
                base_humidity: vec![0.0; STANDARD_LAYERS.len()],
                levels: vec![],
            };
            m.layer[0] = 0.0;
            m.base_temperature[0] = temperature;
            m.base_pressure[0] = pressure;
            m.base_humidity[0] = relative_humidity;
        }
        let first = if altitude > 0.0 { 2 } else { 1 };
        for i in first..m.base_pressure.len() {
            let sample = geopotential_to_geometric(m.layer[i] - 1.0);
            let c = m.exact(sample);
            m.base_pressure[i] = c.pressure;
            m.base_humidity[i] = c.relative_humidity;
        }
        let max = geopotential_to_geometric(m.layer[m.layer.len() - 1]);
        let size = libm::ceil(max / DELTA) as usize;
        m.levels = (0..size).map(|i| m.exact(i as f64 * DELTA)).collect();
        Ok(m)
    }

    /// `new ExtendedISAModel()`.
    pub fn standard() -> Self {
        Self::new(0.0, STANDARD_TEMPERATURE, STANDARD_PRESSURE, 0.0)
            .expect("the standard day is valid")
    }

    /// ExtendedISAModel.getExactConditions.
    fn exact(&self, altitude: f64) -> Atmosphere {
        let last = self.layer.len() - 1;
        let geopotential = clamp(
            geometric_to_geopotential(altitude),
            self.layer[0],
            self.layer[last],
        );
        let mut start = 0;
        while start < last {
            if self.layer[start + 1] > geopotential {
                break;
            }
            start += 1;
        }
        // The top layer has no layer above it; the Java reads one past it only when clamped exactly to the top.
        let upper = (start + 1).min(last);
        let alt_diff = geopotential - self.layer[start];
        let start_temp = self.base_temperature[start];
        let temp_rate =
            (self.base_temperature[upper] - start_temp) / (self.layer[upper] - self.layer[start]);
        let temp = start_temp + alt_diff * temp_rate;
        let press = calculate_pressure(
            geopotential,
            temp,
            self.layer[start],
            start_temp,
            self.base_pressure[start],
        );
        Atmosphere {
            temperature: temp,
            pressure: press,
            relative_humidity: self.base_humidity[start],
            given: None,
        }
    }

    /// InterpolatingAtmosphericModel.getConditions.
    pub fn conditions(&self, altitude: f64) -> Atmosphere {
        if altitude <= 0.0 {
            return self.levels[0];
        }
        let max_index = self.levels.len() - 1;
        if altitude >= DELTA * max_index as f64 {
            return self.levels[max_index];
        }
        let lower_index = libm::floor(altitude / DELTA) as usize;
        let fraction = (altitude - lower_index as f64 * DELTA) / DELTA;
        let (lo, hi) = (self.levels[lower_index], self.levels[lower_index + 1]);
        let lerp = |a: f64, b: f64| a + (b - a) * fraction;
        Atmosphere {
            temperature: lerp(lo.temperature, hi.temperature),
            pressure: lerp(lo.pressure, hi.pressure),
            relative_humidity: lerp(lo.relative_humidity, hi.relative_humidity),
            given: None,
        }
    }
}

/// The facade's AtmosphereProfile: forecast levels, log-pressure interpolated, the standard day's shape outside them.
#[derive(Clone)]
pub struct AtmosphereProfile {
    altitude: Vec<f64>,
    temperature: Vec<f64>,
    log_pressure: Vec<f64>,
    humidity: Vec<f64>,
    standard: ExtendedIsa,
}

impl AtmosphereProfile {
    pub fn new(
        altitude: &[f64],
        temperature: &[f64],
        pressure: &[f64],
        humidity: &[f64],
    ) -> Result<Self, String> {
        let n = altitude.len();
        if n == 0 {
            return Err("an atmosphere profile needs at least one level".into());
        }
        if temperature.len() != n || pressure.len() != n || humidity.len() != n {
            return Err("atmosphere profile columns differ in length".into());
        }
        let mut log_pressure = vec![0.0; n];
        for i in 0..n {
            let which = format!("atmosphere level {} of {n}", i + 1);
            if !altitude[i].is_finite() {
                return Err(format!("{which} has no usable altitude"));
            }
            if i > 0 && !(altitude[i] > altitude[i - 1]) {
                return Err(format!("{which} is not above the level before it"));
            }
            if !(temperature[i] > 0.0) || !temperature[i].is_finite() {
                return Err(format!("{which} needs a positive temperature in kelvin"));
            }
            if !(pressure[i] > 0.0) || !pressure[i].is_finite() {
                return Err(format!("{which} needs a positive pressure in pascals"));
            }
            if i > 0 && !(pressure[i] < pressure[i - 1]) {
                return Err(format!(
                    "{which} has a pressure no lower than the level below it"
                ));
            }
            if !(humidity[i] >= 0.0 && humidity[i] <= 1.0) {
                return Err(format!("{which} needs a relative humidity between 0 and 1"));
            }
            log_pressure[i] = libm::log(pressure[i]);
        }
        Ok(Self {
            altitude: altitude.to_vec(),
            temperature: temperature.to_vec(),
            log_pressure,
            humidity: humidity.to_vec(),
            standard: ExtendedIsa::standard(),
        })
    }

    pub fn conditions(&self, alt: f64) -> Atmosphere {
        let last = self.altitude.len() - 1;
        if alt <= self.altitude[0] {
            return self.standard_shape_from(0, alt);
        }
        if alt >= self.altitude[last] {
            return self.standard_shape_from(last, alt);
        }
        let mut i = 0;
        while self.altitude[i + 1] < alt {
            i += 1;
        }
        let f = (alt - self.altitude[i]) / (self.altitude[i + 1] - self.altitude[i]);
        let lerp = |a: f64, b: f64| a + (b - a) * f;
        Atmosphere {
            temperature: lerp(self.temperature[i], self.temperature[i + 1]),
            pressure: libm::exp(lerp(self.log_pressure[i], self.log_pressure[i + 1])),
            relative_humidity: lerp(self.humidity[i], self.humidity[i + 1]),
            given: None,
        }
    }

    fn standard_shape_from(&self, level: usize, alt: f64) -> Atmosphere {
        let at_level = self.standard.conditions(self.altitude[level]);
        let at_alt = self.standard.conditions(alt);
        Atmosphere {
            temperature: self.temperature[level] + (at_alt.temperature - at_level.temperature),
            pressure: libm::exp(self.log_pressure[level]) * at_alt.pressure / at_level.pressure,
            relative_humidity: self.humidity[level],
            given: None,
        }
    }
}

/// The simulation's atmosphere.
#[derive(Clone)]
pub enum AtmosphereModel {
    Isa(ExtendedIsa),
    Profile(AtmosphereProfile),
    /// RASAero II's, flown only with the rasaeroA aero model.
    Rasaero(RasaeroAir),
}

impl AtmosphereModel {
    pub fn conditions(&self, altitude: f64) -> Atmosphere {
        match self {
            AtmosphereModel::Isa(m) => m.conditions(altitude),
            AtmosphereModel::Profile(m) => m.conditions(altitude),
            AtmosphereModel::Rasaero(m) => m.conditions(altitude),
        }
    }
}

/// WorldCoordinate.REARTH.
pub const REARTH: f64 = 6371000.0;

/// The simulation's gravity model.
#[derive(Clone, Copy, Debug)]
pub enum Gravity {
    /// WGSGravityModel: latitude (rad) and altitude (m) set it.
    Wgs,
    Constant(f64),
}

impl Gravity {
    /// GravityModel.getGravity at a latitude (rad) and altitude (m).
    pub fn gravity(&self, latitude: f64, altitude: f64) -> f64 {
        match *self {
            Gravity::Constant(g) => g,
            Gravity::Wgs => {
                let sin2lat = pow2(libm::sin(latitude));
                let g_0 = 9.7803267714
                    * ((1.0 + 0.00193185138639 * sin2lat)
                        / f64::sqrt(1.0 - 0.00669437999013 * sin2lat));
                g_0 * pow2(REARTH / (REARTH + altitude))
            }
        }
    }
}

/// java.util.Random: the 48-bit linear congruential generator, and nextGaussian's polar method.
#[derive(Clone, Debug)]
pub struct JavaRandom {
    seed: u64,
    stored_gaussian: Option<f64>,
}

const MULTIPLIER: u64 = 0x5DEECE66D;
const MASK: u64 = (1 << 48) - 1;

impl JavaRandom {
    /// `new Random(seed)`.
    pub fn new(seed: i64) -> Self {
        Self {
            seed: (seed as u64 ^ MULTIPLIER) & MASK,
            stored_gaussian: None,
        }
    }

    fn next(&mut self, bits: u32) -> i32 {
        self.seed = (self.seed.wrapping_mul(MULTIPLIER).wrapping_add(0xB)) & MASK;
        (self.seed >> (48 - bits)) as i64 as i32
    }

    pub fn next_double(&mut self) -> f64 {
        let hi = (self.next(26) as i64) << 27;
        let lo = self.next(27) as i64;
        (hi + lo) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    pub fn next_gaussian(&mut self) -> f64 {
        if let Some(g) = self.stored_gaussian.take() {
            return g;
        }
        let (mut v1, mut v2, mut s);
        loop {
            v1 = 2.0 * self.next_double() - 1.0;
            v2 = 2.0 * self.next_double() - 1.0;
            s = v1 * v1 + v2 * v2;
            if !(s >= 1.0 || s == 0.0) {
                break;
            }
        }
        let m = f64::sqrt(-2.0 * libm::log(s) / s);
        self.stored_gaussian = Some(v2 * m);
        v1 * m
    }
}

/// util/PinkNoise: a 1/f^alpha filter over Gaussian draws.
#[derive(Clone, Debug)]
pub struct PinkNoise {
    multipliers: Vec<f64>,
    values: Vec<f64>,
    rnd: JavaRandom,
}

impl PinkNoise {
    pub fn new(alpha: f64, poles: usize, rnd: JavaRandom) -> Self {
        let mut multipliers = vec![0.0; poles];
        let mut a = 1.0;
        for (i, m) in multipliers.iter_mut().enumerate() {
            a = (i as f64 - alpha / 2.0) * a / (i as f64 + 1.0);
            *m = a;
        }
        let mut p = Self {
            multipliers,
            values: vec![0.0; poles],
            rnd,
        };
        for _ in 0..5 * poles {
            p.next_value();
        }
        p
    }

    pub fn next_value(&mut self) -> f64 {
        let mut x = self.rnd.next_gaussian();
        for (m, v) in self.multipliers.iter().zip(self.values.iter()) {
            x -= m * v;
        }
        self.values.rotate_right(1);
        self.values[0] = x;
        x
    }
}

const SEED_RANDOMIZATION: i32 = 0x7343AA03;
const ALPHA: f64 = 5.0 / 3.0;
const POLES: usize = 2;
const STDDEV: f64 = 2.252;
/// PinkNoiseWindModel.DELTA_T.
const WIND_DELTA_T: f64 = 0.05;

/// PinkNoiseWindModel: an average wind with pink-noise gusts, drawn every 0.05 s and interpolated.
#[derive(Clone, Debug)]
pub struct PinkNoiseWind {
    pub average: f64,
    pub direction: f64,
    pub standard_deviation: f64,
    seed: i32,
    source: Option<PinkNoise>,
    time1: f64,
    value1: f64,
    value2: f64,
}

impl PinkNoiseWind {
    /// `new PinkNoiseWindModel(seed)`.
    pub fn new(seed: i32) -> Self {
        Self {
            average: 0.0,
            direction: PI / 2.0,
            standard_deviation: 0.0,
            seed: seed ^ SEED_RANDOMIZATION,
            source: None,
            time1: 0.0,
            value1: 0.0,
            value2: 0.0,
        }
    }

    pub fn set_seed(&mut self, seed: i32) {
        self.seed = seed ^ SEED_RANDOMIZATION;
        self.source = None;
    }

    pub fn set_direction(&mut self, direction: f64) {
        if direction == self.direction {
            return;
        }
        self.direction = reduce_2pi(direction);
    }

    fn turbulence_intensity(&self) -> f64 {
        use crate::aero::math::equals;
        if equals(self.average, 0.0) {
            return if equals(self.standard_deviation, 0.0) {
                0.0
            } else {
                1.0
            };
        }
        self.standard_deviation / self.average
    }

    /// setAverage: keeps the turbulence intensity, and a negative speed turns the wind round.
    pub fn set_average(&mut self, mut average: f64) {
        if average < 0.0 {
            average = -average;
            self.set_direction(PI + self.direction);
        }
        if average == self.average {
            return;
        }
        let intensity = self.turbulence_intensity();
        self.average = average;
        self.set_standard_deviation(intensity * self.average);
    }

    pub fn set_standard_deviation(&mut self, sd: f64) {
        if sd == self.standard_deviation {
            return;
        }
        self.standard_deviation = sd.max(0.0);
    }

    /// getWindVelocity: (east, north, up) m/s at a time.
    pub fn velocity(&mut self, time: f64) -> [f64; 3] {
        if self.source.is_none() || time < self.time1 {
            let mut source = PinkNoise::new(ALPHA, POLES, JavaRandom::new(self.seed as i64));
            self.time1 = 0.0;
            self.value1 = source.next_value();
            self.value2 = source.next_value();
            self.source = Some(source);
        }
        let source = self.source.as_mut().expect("set above");
        while self.time1 + WIND_DELTA_T < time {
            self.value1 = self.value2;
            self.value2 = source.next_value();
            self.time1 += WIND_DELTA_T;
        }
        let a = (time - self.time1) / WIND_DELTA_T;
        let speed = self.average
            + (self.value1 * (1.0 - a) + self.value2 * a) * self.standard_deviation / STDDEV;
        [
            speed * libm::sin(self.direction),
            speed * libm::cos(self.direction),
            0.0,
        ]
    }
}

/// MultiLevelPinkNoiseWindModel: a pink-noise wind per altitude, interpolated between levels.
#[derive(Clone, Debug)]
pub struct MultiLevelWind {
    /// (altitude, model), ascending.
    levels: Vec<(f64, PinkNoiseWind)>,
    pub agl: bool,
}

impl MultiLevelWind {
    /// Levels as the facade adds them: altitude, speed, direction and standard deviation each, seeded after.
    pub fn new(levels: &[(f64, f64, f64, f64)], seed: i32, agl: bool) -> Result<Self, String> {
        let mut out: Vec<(f64, PinkNoiseWind)> = Vec::with_capacity(levels.len());
        for &(altitude, speed, direction, sd) in levels {
            // A fresh PinkNoiseWindModel seeds itself randomly; setSeed below replaces it.
            let mut w = PinkNoiseWind::new(0);
            w.set_direction(direction);
            w.set_average(speed);
            w.set_standard_deviation(sd);
            let at = out.partition_point(|(a, _)| *a < altitude);
            if out.get(at).is_some_and(|(a, _)| *a == altitude) {
                return Err(format!(
                    "Wind level already exists for altitude: {altitude}"
                ));
            }
            out.insert(at, (altitude, w));
        }
        for (i, (_, w)) in out.iter_mut().enumerate() {
            w.set_seed(seed.wrapping_mul(31).wrapping_add(i as i32));
        }
        Ok(Self { levels: out, agl })
    }

    pub fn velocity(&mut self, time: f64, altitude: f64) -> [f64; 3] {
        let n = self.levels.len();
        if n == 0 {
            return [0.0; 3];
        }
        let at = self.levels.partition_point(|(a, _)| *a < altitude);
        if at < n && self.levels[at].0 == altitude {
            return self.levels[at].1.velocity(time);
        }
        if at == 0 {
            return self.levels[0].1.velocity(time);
        }
        if at == n {
            return self.levels[n - 1].1.velocity(time);
        }
        let (lower_alt, upper_alt) = (self.levels[at - 1].0, self.levels[at].0);
        let fraction = (altitude - lower_alt) / (upper_alt - lower_alt);
        let lo = self.levels[at - 1].1.velocity(time);
        let hi = self.levels[at].1.velocity(time);
        [
            lo[0] + (hi[0] - lo[0]) * fraction,
            lo[1] + (hi[1] - lo[1]) * fraction,
            lo[2] + (hi[2] - lo[2]) * fraction,
        ]
    }
}

/// The simulation's wind.
#[derive(Clone)]
pub enum Wind {
    Single(PinkNoiseWind),
    Levels(MultiLevelWind),
}

impl Wind {
    /// WindModel.getWindVelocity(time, altitudeMSL, altitudeAGL).
    pub fn velocity(&mut self, time: f64, altitude_msl: f64, altitude_agl: f64) -> [f64; 3] {
        match self {
            Wind::Single(w) => w.velocity(time),
            Wind::Levels(w) => {
                let altitude = if w.agl { altitude_agl } else { altitude_msl };
                w.velocity(time, altitude)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn java_random_matches_the_jdk_sequence() {
        // The JDK's first draws from new Random(42): nextInt() -1170105035, or nextDouble() 0.7275636800328681.
        let mut r = JavaRandom::new(42);
        assert_eq!(r.next(32), -1170105035);
        let mut r = JavaRandom::new(42);
        assert_eq!(r.next_double(), 0.7275636800328681);
        let mut g = JavaRandom::new(42);
        let a = g.next_gaussian();
        let b = g.next_gaussian();
        assert!(a.is_finite() && b.is_finite() && a != b);
    }

    #[test]
    fn the_standard_atmosphere_matches_the_aero_tables() {
        let isa = ExtendedIsa::standard();
        for alt in [0.0, 750.0, 5000.0, 11500.0, 40000.0] {
            assert_eq!(
                isa.conditions(alt),
                crate::aero::atmosphere::standard_atmosphere(alt),
                "{alt}"
            );
        }
    }

    #[test]
    fn site_conditions_hold_at_the_site_and_thin_above_it() {
        let isa = ExtendedIsa::new(1500.0, 300.0, 85000.0, 0.4).unwrap();
        let at_site = isa.conditions(1500.0);
        assert!((at_site.temperature - 300.0).abs() < 0.5);
        assert!((at_site.pressure - 85000.0).abs() < 100.0);
        assert!(isa.conditions(4000.0).pressure < at_site.pressure);
        assert!(ExtendedIsa::new(20000.0, 300.0, 85000.0, 0.0).is_err());
    }

    #[test]
    fn a_profile_interpolates_log_pressure_between_levels() {
        let p = AtmosphereProfile::new(
            &[0.0, 1000.0],
            &[290.0, 284.0],
            &[100000.0, 89000.0],
            &[0.5, 0.3],
        )
        .unwrap();
        let mid = p.conditions(500.0);
        assert_eq!(mid.temperature, 287.0);
        assert!((mid.pressure - f64::sqrt(100000.0 * 89000.0)).abs() < 1e-6);
        assert!(p.conditions(3000.0).pressure < 89000.0);
        assert!(
            AtmosphereProfile::new(&[0.0, 0.0], &[290.0, 290.0], &[1e5, 9e4], &[0.0, 0.0]).is_err()
        );
    }

    #[test]
    fn calm_air_is_still_and_gusts_average_out() {
        let mut calm = PinkNoiseWind::new(42);
        assert_eq!(calm.velocity(3.0), [0.0, 0.0, 0.0]);
        let mut w = PinkNoiseWind::new(42);
        w.set_average(5.0);
        w.set_standard_deviation(1.0);
        let mut sum = 0.0;
        for i in 0..20000 {
            let v = w.velocity(i as f64 * 0.05);
            sum += f64::sqrt(v[0] * v[0] + v[1] * v[1]);
        }
        assert!((sum / 20000.0 - 5.0).abs() < 0.5);
    }

    #[test]
    fn levels_interpolate_between_altitudes() {
        let mut m = MultiLevelWind::new(
            &[(0.0, 2.0, PI / 2.0, 0.0), (1000.0, 6.0, PI / 2.0, 0.0)],
            42,
            false,
        )
        .unwrap();
        let v = m.velocity(1.0, 500.0);
        assert!((v[0] - 4.0).abs() < 1e-12);
        assert!(
            MultiLevelWind::new(&[(0.0, 2.0, 0.0, 0.0), (0.0, 3.0, 0.0, 0.0)], 1, false).is_err()
        );
    }

    #[test]
    fn wgs_gravity_is_strongest_at_the_poles() {
        let g = Gravity::Wgs;
        assert!(g.gravity(PI / 2.0, 0.0) > g.gravity(0.0, 0.0));
        assert!(g.gravity(0.5, 10000.0) < g.gravity(0.5, 0.0));
        assert_eq!(Gravity::Constant(9.81).gravity(0.3, 100.0), 9.81);
    }
}
