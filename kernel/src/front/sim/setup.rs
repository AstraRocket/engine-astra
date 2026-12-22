//! The front of a flight: SimulationOptions read as OpenRocketEngine.buildConditions reads the JSON the host's
//! OpenRocket backend sends it (the same defaults, checks and messages, the lookup tables parsed as lookupOf parses
//! them) and written into the kernel's FlightOptions buffer, with a second buffer for the rail exit probe's flight
//! (railLengthNeeded's conditions) when one is asked for. Custom expressions are compiled into the options and
//! calculated by the kernel during the flight.
use super::lookup::{LookupTable, lookup_table};
use super::rules::{RuleTargets, air_start_fields, roll_fields, rule_rows, stop_fields};
use crate::bytes::write_at;
use crate::front::expressions::check::ExpressionSpec;
use crate::front::expressions::program::compile_expressions;
use crate::front::text::java_double;
use crate::layout::{
    ATMOSPHERE_PROFILE, ATMOSPHERE_RASAERO, ATMOSPHERE_SITE, ATMOSPHERE_STANDARD, FlightLevel,
    FlightOptions, FlightRule, FlightTableRow, GEODETIC_FLAT, GEODETIC_SPHERICAL, GEODETIC_WGS84,
    GRAVITY_CONSTANT, GRAVITY_WGS, STEPPER_RK4, STEPPER_RK6,
};
use crate::sim::rasaero_air::RasaeroAir;
use core::f64::consts::PI;
use core::mem::size_of;
use serde_json::Value;

/// ExtendedISAModel's standard day.
const STANDARD_TEMPERATURE: f64 = 288.15;
pub const STANDARD_PRESSURE: f64 = 101325.0;
const STANDARD_RELATIVE_HUMIDITY: f64 = 0.0;
/// ExtendedISAModel's first layer above the site: the site must sit below it (geopotential m).
const FIRST_LAYER: f64 = 11000.0;
const ISA_EARTH_RADIUS: f64 = 6356766.0;
/// RK4SimulationStepper.RECOMMENDED_ANGLE_STEP.
const RECOMMENDED_ANGLE_STEP: f64 = (3.0 * PI) / 180.0;
/// OpenRocketEngine.PROBE_ROD_M and PROBE_MAX_TIME_S: the probe's rod is never cleared, and it answers well before.
const PROBE_ROD_LENGTH: f64 = 1.0e6;
const PROBE_MAX_TIME: f64 = 60.0;

/// An option, where JSON null is the JavaScript undefined it stands for.
pub fn opt<'a>(o: &'a Value, key: &str) -> Option<&'a Value> {
    o.get(key).filter(|v| !v.is_null())
}

/// JsonLite.dbl: a JSON number, or the fallback for one the host's JSON writes as null (NaN, infinity) or leaves out.
pub fn dbl(v: Option<&Value>, fallback: f64) -> f64 {
    match v.and_then(Value::as_f64) {
        // JSON writes -0 as 0.
        Some(x) if x.is_finite() => {
            if x == 0.0 {
                0.0
            } else {
                x
            }
        }
        _ => fallback,
    }
}

/// Java's (int) of a double: truncated, saturated, NaN to 0.
fn java_int(d: f64) -> i32 {
    d as i32
}

/// JavaScript's String() of an option, for a message.
fn js_string(v: Option<&Value>) -> String {
    match v {
        None => "undefined".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(other) => other.to_string(),
    }
}

/// A string option lower-cased, or its default.
fn lower(o: &Value, key: &str, default: &str) -> String {
    opt(o, key)
        .and_then(Value::as_str)
        .unwrap_or(default)
        .to_lowercase()
}

/// OpenRocketEngine.stepperOf: an unknown name is refused.
fn stepper_of(o: &Value) -> Result<u32, String> {
    match lower(o, "stepper", "rk4").as_str() {
        "rk4" => Ok(STEPPER_RK4),
        "rk6" => Ok(STEPPER_RK6),
        _ => Err(format!(
            "Unknown stepper: {} (expected rk4 or rk6)",
            js_string(opt(o, "stepper"))
        )),
    }
}

/// ExtendedISAModel(altitude, temperature, pressure, humidity)'s checks.
fn check_site(altitude: f64, temperature: f64, pressure: f64, humidity: f64) -> Result<(), String> {
    if (ISA_EARTH_RADIUS * altitude) / (ISA_EARTH_RADIUS + altitude) >= FIRST_LAYER {
        return Err("Too high first altitude".to_string());
    }
    if temperature <= 0.0 {
        return Err("Temperature must be positive (Kelvin)".to_string());
    }
    if pressure <= 0.0 {
        return Err("Pressure must be positive (Pascals)".to_string());
    }
    if humidity < 0.0 || humidity > 1.0 {
        return Err("Relative humidity must be between 0 and 1".to_string());
    }
    Ok(())
}

type Level = [f64; 4];

/// OpenRocketEngine.atmosphereProfileOf, then AtmosphereProfile's checks.
fn atmosphere_profile(
    levels: &[Value],
    launch_altitude: f64,
    temperature: f64,
    pressure: f64,
    humidity: f64,
) -> Result<Vec<Level>, String> {
    let mut rows: Vec<Level> = levels
        .iter()
        .map(|l| {
            [
                dbl(opt(l, "altitude"), f64::NAN),
                dbl(opt(l, "temperature"), f64::NAN),
                dbl(opt(l, "pressure"), f64::NAN),
                dbl(opt(l, "relativeHumidity"), STANDARD_RELATIVE_HUMIDITY),
            ]
        })
        .collect();
    // Double.compare: NaN sorts last; List.sort is stable.
    rows.sort_by(|a, b| match (a[0].is_nan(), b[0].is_nan()) {
        (true, true) => core::cmp::Ordering::Equal,
        (true, false) => core::cmp::Ordering::Greater,
        (false, true) => core::cmp::Ordering::Less,
        (false, false) => a[0].partial_cmp(&b[0]).unwrap(),
    });
    if !temperature.is_nan() && !pressure.is_nan() {
        rows.retain(|r| !(r[0] <= launch_altitude || !(r[2] < pressure)));
        let site_humidity = if !humidity.is_nan() {
            humidity
        } else if rows.is_empty() {
            STANDARD_RELATIVE_HUMIDITY
        } else {
            rows[0][3]
        };
        rows.insert(0, [launch_altitude, temperature, pressure, site_humidity]);
    }
    let n = rows.len();
    if n == 0 {
        return Err("an atmosphere profile needs at least one level".to_string());
    }
    for (i, &[alt, t, p, rh]) in rows.iter().enumerate() {
        let which = format!("atmosphere level {} of {n}", i + 1);
        if !alt.is_finite() {
            return Err(format!("{which} has no usable altitude"));
        }
        if i > 0 && !(alt > rows[i - 1][0]) {
            return Err(format!("{which} is not above the level before it"));
        }
        if !(t > 0.0) || !t.is_finite() {
            return Err(format!("{which} needs a positive temperature in kelvin"));
        }
        if !(p > 0.0) || !p.is_finite() {
            return Err(format!("{which} needs a positive pressure in pascals"));
        }
        if i > 0 && !(p < rows[i - 1][2]) {
            return Err(format!(
                "{which} has a pressure no lower than the level below it"
            ));
        }
        if !(0.0..=1.0).contains(&rh) {
            return Err(format!("{which} needs a relative humidity between 0 and 1"));
        }
    }
    Ok(rows)
}

/// The wind levels as buildConditions adds them, refused as it refuses them.
fn wind_levels(levels: &[Value]) -> Result<Vec<Level>, String> {
    let mut seen: Vec<f64> = Vec::new();
    let mut out = Vec::new();
    for (i, l) in levels.iter().enumerate() {
        let altitude = dbl(opt(l, "altitude"), f64::NAN);
        if !altitude.is_finite() {
            return Err(format!(
                "wind level {} of {} has no usable altitude",
                i + 1,
                levels.len()
            ));
        }
        if seen.contains(&altitude) {
            return Err(format!(
                "wind levels repeat the altitude {} m (level {}); each level needs its own altitude",
                java_double(altitude),
                i + 1
            ));
        }
        seen.push(altitude);
        out.push([
            altitude,
            dbl(opt(l, "speed"), 0.0),
            dbl(opt(l, "direction"), PI / 2.0),
            dbl(opt(l, "stddev"), 0.0),
        ]);
    }
    Ok(out)
}

/// How much of the series a flight records.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SeriesMode {
    Summary,
    Full,
}

/// The custom expressions a flight was given: the list, and the symbols of those it calculates.
#[derive(Clone, Debug)]
pub struct FlightExpressions {
    pub list: Vec<Value>,
    pub symbols: Vec<String>,
}

/// A flight's options buffer, how much of the series it records, and the rail exit probe's flight.
pub struct FlightSetup {
    pub options: Vec<u8>,
    pub series: SeriesMode,
    /// The probe flight's options, when the options ask for the rail length needed.
    pub probe: Option<Vec<u8>>,
    /// Which lookup tables replace the calculated aerodynamics, which drops the calculators' warnings.
    pub drag_table: bool,
    pub stability_table: bool,
    /// The simulation's launcher is a rail, not a rod: guide-aware clearance then follows its buttons, a rod its lugs.
    pub rail_launcher: bool,
    /// The custom expressions the flight was given, when it is given any.
    pub expressions: Option<FlightExpressions>,
    /// The flight flies RASAero II's atmosphere, which only the rasaeroA aero model may.
    pub rasaero_air: bool,
    /// The flight's rail buttons are RASAero II's rail guide (`railGuide: "rasaero"`), which only the rasaeroA aero
    /// model may: the `rasaeroRailGuide` term set for this flight alone.
    pub rasaero_rail_guide: bool,
}

/// The `railGuide` option: "rasaero" for RASAero II's rail guide drag on the rail buttons, unset for OpenRocket's.
pub fn rail_guide_option(o: &Value) -> Result<bool, String> {
    match opt(o, "railGuide") {
        None => Ok(false),
        Some(Value::String(s)) if s == "rasaero" => Ok(true),
        other => Err(format!("Unknown rail guide: {}", js_string(other))),
    }
}

/// The lookup tables' rows as FlightTableRow rows, the drag table's first.
fn table_rows(tables: &[&Option<LookupTable>]) -> Vec<FlightTableRow> {
    tables
        .iter()
        .flat_map(|t| t.iter().flat_map(|t| t.rows.iter()))
        .map(|r| FlightTableRow {
            mach: r.mach,
            aoa: r.aoa,
            a: r.values.first().copied().unwrap_or(0.0),
            b: r.values.get(1).copied().unwrap_or(0.0),
            c: r.values.get(2).copied().unwrap_or(0.0),
        })
        .collect()
}

fn strings(v: Option<&Value>) -> Option<Vec<String>> {
    v.and_then(Value::as_array).map(|a| {
        a.iter()
            .map(|s| match s {
                Value::String(s) => s.clone(),
                other => other.to_string(),
            })
            .collect()
    })
}

/// The options as the host's OpenRocket backend and OpenRocketEngine.simulateJson read them, written for the kernel.
/// The backend's own defaults (a 1 m rod, no wind, a 0.05 s step, launch at sea level) are the facade's too. Custom
/// expressions are read once every option buildConditions reads has been checked, as simulateJson reads them after
/// it; astra's own options (rules.rs) come after them. The rail exit probe's flight calculates none. `targets` resolves the stages and recovery devices the event rules
/// name.
pub fn flight_setup(o: &Value, targets: &RuleTargets) -> Result<FlightSetup, String> {
    let series = match opt(o, "series") {
        None => SeriesMode::Summary,
        Some(Value::String(s)) if s == "summary" => SeriesMode::Summary,
        Some(Value::String(s)) if s == "full" => SeriesMode::Full,
        other => return Err(format!("Unknown series mode: {}", js_string(other))),
    };
    let stepper = stepper_of(o)?;
    let launch_altitude = dbl(opt(o, "launchAltitude"), 0.0);
    let temperature = dbl(opt(o, "temperature"), f64::NAN);
    let pressure = dbl(opt(o, "pressure"), f64::NAN);
    let humidity = dbl(opt(o, "relativeHumidity"), f64::NAN);
    let mut atmosphere = ATMOSPHERE_STANDARD;
    let mut atmosphere_levels: Vec<Level> = Vec::new();
    let (mut site_temperature, mut site_pressure, mut site_humidity) = (
        STANDARD_TEMPERATURE,
        STANDARD_PRESSURE,
        STANDARD_RELATIVE_HUMIDITY,
    );
    let profile = opt(o, "atmosphereLevels")
        .and_then(Value::as_array)
        .filter(|l| !l.is_empty());
    let rasaero_air = match opt(o, "atmosphere") {
        None => false,
        Some(Value::String(s)) if s == "rasaero" => true,
        other => return Err(format!("Unknown atmosphere: {}", js_string(other))),
    };
    if rasaero_air {
        // RASAero II's air from the pad's temperature and pressure, its own standard day's where one is not given.
        if profile.is_some() {
            return Err("The RASAero II atmosphere does not fly atmosphere levels".to_string());
        }
        atmosphere = ATMOSPHERE_RASAERO;
        site_temperature = if temperature.is_nan() {
            RasaeroAir::standard_temperature(launch_altitude)
        } else {
            temperature
        };
        site_pressure = if pressure.is_nan() {
            RasaeroAir::standard_pressure(launch_altitude)
        } else {
            pressure
        };
        site_humidity = 0.0;
        RasaeroAir::new(launch_altitude, site_temperature, site_pressure)?;
    } else if let Some(levels) = profile {
        atmosphere = ATMOSPHERE_PROFILE;
        atmosphere_levels =
            atmosphere_profile(levels, launch_altitude, temperature, pressure, humidity)?;
    } else if !temperature.is_nan() || !pressure.is_nan() || !humidity.is_nan() {
        atmosphere = ATMOSPHERE_SITE;
        if !temperature.is_nan() {
            site_temperature = temperature;
        }
        if !pressure.is_nan() {
            site_pressure = pressure;
        }
        if !humidity.is_nan() {
            site_humidity = humidity;
        }
        check_site(
            launch_altitude,
            site_temperature,
            site_pressure,
            site_humidity,
        )?;
    }
    // flightCalculator, between the atmosphere and the wind levels.
    let drag = lookup_table(
        "dragLookup",
        strings(opt(o, "dragLookup")).as_deref(),
        &["cd"],
    )?;
    let stability = lookup_table(
        "stabilityLookup",
        strings(opt(o, "stabilityLookup")).as_deref(),
        &["cn", "cm", "cp"],
    )?;
    let wind = match opt(o, "windLevels").and_then(Value::as_array) {
        Some(levels) if !levels.is_empty() => wind_levels(levels)?,
        _ => Vec::new(),
    };
    let geodetic = lower(o, "geodetic", "spherical");
    let max_angle_step = dbl(opt(o, "maxAngleStep"), f64::NAN);
    let time_step = dbl(opt(o, "timeStep"), 0.05);
    let list: Vec<Value> = opt(o, "expressions")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let specs: Vec<ExpressionSpec> = list
        .iter()
        .map(|e| ExpressionSpec {
            symbol: e
                .get("symbol")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
            expression: e
                .get("expression")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
        })
        .collect();
    let compiled = compile_expressions(&specs)?;
    let expressions = (!list.is_empty()).then(|| FlightExpressions {
        list: list.clone(),
        symbols: compiled.symbols.clone(),
    });
    let mut levels = atmosphere_levels.clone();
    levels.extend(wind.iter().copied());
    let rows = table_rows(&[&drag, &stability]);
    let max_time = dbl(opt(o, "maxTime"), 1200.0);
    let rail_exit_min_speed = dbl(opt(o, "railExitMinSpeed"), f64::NAN);
    // astra's own (rules.rs): desktop's AirStart and StopSimulation, and the event rules; the probe's flight too.
    let air = air_start_fields(opt(o, "airStart"))?;
    let stop = stop_fields(opt(o, "stopSimulation"))?;
    let ruled: Vec<FlightRule> = rule_rows(opt(o, "rules"), targets)?;
    let roll = roll_fields(opt(o, "rollControl"))?;
    let base = FlightOptions {
        geodetic: match geodetic.as_str() {
            "flat" => GEODETIC_FLAT,
            "wgs84" => GEODETIC_WGS84,
            _ => GEODETIC_SPHERICAL,
        },
        gravity_model: if lower(o, "gravityModel", "wgs") == "constant" {
            GRAVITY_CONSTANT
        } else {
            GRAVITY_WGS
        },
        atmosphere,
        atmosphere_level_count: atmosphere_levels.len() as u32,
        wind_level_count: wind.len() as u32,
        wind_agl: u32::from(lower(o, "windAltitudeReference", "msl") == "agl"),
        random_seed: java_int(dbl(opt(o, "randomSeed"), 42.0)) as u32,
        stepper,
        guide_aware: u32::from(opt(o, "guideAwareRodClearance") == Some(&Value::Bool(true))),
        drag_row_count: drag.as_ref().map_or(0, |t| t.rows.len() as u32),
        drag_has_aoa: u32::from(drag.as_ref().is_some_and(|t| t.has_aoa)),
        stability_row_count: stability.as_ref().map_or(0, |t| t.rows.len() as u32),
        stability_has_aoa: u32::from(stability.as_ref().is_some_and(|t| t.has_aoa)),
        expressions: 0,
        air_start: air.air_start,
        stop_simulation: stop.stop,
        stop_step: stop.step,
        rule_count: ruled.len() as u32,
        roll_control: roll.roll,
        roll_reserved: 0,
        rod_length: 0.0,
        rod_angle: dbl(opt(o, "launchRodAngle"), 0.0),
        rod_direction: dbl(opt(o, "launchRodDirection"), PI / 2.0),
        launch_latitude: dbl(opt(o, "launchLatitude"), 28.61),
        launch_longitude: dbl(opt(o, "launchLongitude"), -80.6),
        launch_altitude,
        temperature: site_temperature,
        pressure: site_pressure,
        relative_humidity: site_humidity,
        constant_gravity: dbl(opt(o, "constantGravity"), 9.80665),
        max_angle_step: if !max_angle_step.is_nan() && max_angle_step > 0.0 {
            max_angle_step
        } else {
            RECOMMENDED_ANGLE_STEP
        },
        time_step: if time_step > 0.0 { time_step } else { 0.05 },
        max_time: 0.0,
        wind_average: dbl(opt(o, "windAverage"), 0.0),
        wind_std_deviation: dbl(opt(o, "windStdDeviation"), 0.0),
        wind_direction: dbl(opt(o, "windDirection"), PI / 2.0),
        recovery_speed_warning: dbl(opt(o, "recoverySpeedWarn"), 20.0),
        main_high_speed_warning: dbl(opt(o, "mainHighSpeedWarn"), 30.48),
        main_low_speed_warning: dbl(opt(o, "mainLowSpeedWarn"), 15.24),
        rail_probe_speed: f64::NAN,
        air_start_altitude: air.altitude,
        air_start_velocity: air.velocity,
        stop_time: stop.time,
        roll_start_time: roll.start_time,
        roll_set_point: roll.set_point,
        roll_fin_rate: roll.fin_rate,
        roll_max_fin_angle: roll.max_fin_angle,
        roll_kp: roll.kp,
        roll_ki: roll.ki,
    };
    let write =
        |rod_length: f64, flight_max_time: f64, rail_probe_speed: f64, program: Option<&[u8]>| {
            let tables_end = size_of::<FlightOptions>()
                + levels.len() * size_of::<FlightLevel>()
                + rows.len() * size_of::<FlightTableRow>()
                + ruled.len() * size_of::<FlightRule>();
            let mut bytes = vec![0u8; tables_end + program.map_or(0, <[u8]>::len)];
            let header = FlightOptions {
                expressions: u32::from(program.is_some()),
                rod_length,
                max_time: flight_max_time,
                rail_probe_speed,
                ..base
            };
            write_at(&mut bytes, 0, header);
            let mut at = size_of::<FlightOptions>();
            for &[altitude, a, b, c] in &levels {
                write_at(&mut bytes, at, FlightLevel { altitude, a, b, c });
                at += size_of::<FlightLevel>();
            }
            for row in &rows {
                write_at(&mut bytes, at, *row);
                at += size_of::<FlightTableRow>();
            }
            for rule in &ruled {
                write_at(&mut bytes, at, *rule);
                at += size_of::<FlightRule>();
            }
            if let Some(p) = program {
                bytes[tables_end..].copy_from_slice(p);
            }
            bytes
        };
    let probe = (rail_exit_min_speed.is_finite() && rail_exit_min_speed > 0.0).then(|| {
        // railLengthNeeded: the same conditions on a rod no flight clears, for at most a minute, calculating no
        // expression.
        write(
            PROBE_ROD_LENGTH,
            max_time.min(PROBE_MAX_TIME),
            rail_exit_min_speed,
            None,
        )
    });
    Ok(FlightSetup {
        // A range samples at the simulation's time step, the one written here.
        options: write(
            dbl(opt(o, "launchRodLength"), 1.0),
            max_time,
            f64::NAN,
            compiled.program.as_deref(),
        ),
        series,
        probe,
        drag_table: drag.is_some(),
        stability_table: stability.is_some(),
        rasaero_air,
        rasaero_rail_guide: rail_guide_option(o)?,
        // As OpenRocketEngine.railLauncher: "rail", else a rod, the host's default when unset.
        rail_launcher: opt(o, "launcher").and_then(Value::as_str) == Some("rail"),
        expressions,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bytes::read_at;
    use serde_json::json;

    fn setup(o: Value) -> Result<FlightSetup, String> {
        flight_setup(&o, &RuleTargets::default())
    }

    fn header(bytes: &[u8]) -> FlightOptions {
        read_at(bytes, 0).unwrap()
    }

    /// The options read back, and the level rows after them.
    fn read_back(o: Value) -> (FlightOptions, Vec<[f64; 4]>) {
        let s = setup(o).unwrap();
        let h = header(&s.options);
        let levels = (size_of::<FlightOptions>()..s.options.len())
            .step_by(size_of::<FlightLevel>())
            .map(|at| {
                let l: FlightLevel = read_at(&s.options, at).unwrap();
                [l.altitude, l.a, l.b, l.c]
            })
            .collect();
        (h, levels)
    }

    #[test]
    fn fills_in_the_facade_defaults() {
        let (o, _) = read_back(json!({}));
        assert_eq!(o.rod_length, 1.0);
        assert_eq!(o.rod_direction, PI / 2.0);
        assert_eq!(o.launch_latitude, 28.61);
        assert_eq!(o.launch_longitude, -80.6);
        assert_eq!(o.geodetic, GEODETIC_SPHERICAL);
        assert_eq!(o.atmosphere, ATMOSPHERE_STANDARD);
        assert_eq!(o.time_step, 0.05);
        assert_eq!(o.max_time, 1200.0);
        assert_eq!(o.max_angle_step, 3.0 * PI / 180.0);
        assert_eq!(o.random_seed, 42);
        assert_eq!(o.wind_direction, PI / 2.0);
        assert_eq!(o.constant_gravity, 9.80665);
    }

    #[test]
    fn casts_the_seed_as_java_does_and_ignores_a_step_that_is_not_positive() {
        assert_eq!(
            read_back(json!({"launchRodLength": null})).0.rod_length,
            1.0
        );
        assert_eq!(
            read_back(json!({"randomSeed": 1e12})).0.random_seed,
            2147483647
        );
        assert_eq!(
            read_back(json!({"randomSeed": -3.7})).0.random_seed as i32,
            -3
        );
        assert_eq!(read_back(json!({"timeStep": -1})).0.time_step, 0.05);
        assert_eq!(
            read_back(json!({"maxAngleStep": 0})).0.max_angle_step,
            3.0 * PI / 180.0
        );
        let flat = read_back(json!({"geodetic": "flat", "gravityModel": "constant"})).0;
        assert_eq!(flat.geodetic, GEODETIC_FLAT);
        assert_eq!(
            read_back(json!({"gravityModel": "Constant"}))
                .0
                .gravity_model,
            GRAVITY_CONSTANT
        );
    }

    #[test]
    fn rasaeros_atmosphere_takes_its_own_standard_day_for_what_the_pad_does_not_give() {
        let (o, _) = read_back(json!({"atmosphere": "rasaero", "launchAltitude": 1143.0}));
        assert_eq!(o.atmosphere, ATMOSPHERE_RASAERO);
        assert_eq!(o.temperature, RasaeroAir::standard_temperature(1143.0));
        assert_eq!(o.pressure, RasaeroAir::standard_pressure(1143.0));
        let (o, _) = read_back(
            json!({"atmosphere": "rasaero", "temperature": 300, "relativeHumidity": 0.5}),
        );
        assert_eq!((o.temperature, o.relative_humidity), (300.0, 0.0));
        let refused = |o: Value| setup(o).err().unwrap();
        assert_eq!(
            refused(json!({"atmosphere": "rasaero", "pressure": -1})),
            "Pressure must be positive (Pascals)"
        );
        assert_eq!(
            refused(json!({"atmosphere": "isa"})),
            "Unknown atmosphere: isa"
        );
        assert_eq!(
            refused(json!({"atmosphere": "rasaero", "atmosphereLevels": [
                {"altitude": 0, "temperature": 288, "pressure": 101325}
            ]})),
            "The RASAero II atmosphere does not fly atmosphere levels"
        );
    }

    #[test]
    fn bases_the_standard_day_at_the_site_when_any_site_condition_is_given() {
        let (o, _) = read_back(json!({"launchAltitude": 800, "pressure": 90000}));
        assert_eq!(o.atmosphere, ATMOSPHERE_SITE);
        assert_eq!(o.temperature, 288.15);
        assert_eq!(o.pressure, 90000.0);
        let refused = |o: Value| setup(o).err().unwrap();
        assert_eq!(
            refused(json!({"temperature": -5})),
            "Temperature must be positive (Kelvin)"
        );
        assert_eq!(
            refused(json!({"relativeHumidity": 2})),
            "Relative humidity must be between 0 and 1"
        );
        assert!(
            refused(json!({"launchAltitude": 20000, "pressure": 9e4}))
                .contains("Too high first altitude")
        );
    }

    #[test]
    fn anchors_a_profile_at_the_site_and_refuses_one_out_of_order() {
        let (o, levels) = read_back(json!({
            "launchAltitude": 100, "temperature": 290, "pressure": 100000,
            "atmosphereLevels": [
                {"altitude": 2000, "temperature": 280, "pressure": 80000, "relativeHumidity": 0.1},
                {"altitude": 50, "temperature": 291, "pressure": 101000, "relativeHumidity": 0.2},
                {"altitude": 1000, "temperature": 284, "pressure": 90000, "relativeHumidity": 0.3},
            ],
        }));
        assert_eq!(o.atmosphere, ATMOSPHERE_PROFILE);
        assert_eq!(
            levels,
            vec![
                [100.0, 290.0, 100000.0, 0.3],
                [1000.0, 284.0, 90000.0, 0.3],
                [2000.0, 280.0, 80000.0, 0.1]
            ]
        );
        let out_of_order = setup(json!({"atmosphereLevels": [
            {"altitude": 0, "temperature": 290, "pressure": 1e5, "relativeHumidity": 0},
            {"altitude": 500, "temperature": 285, "pressure": 1e5, "relativeHumidity": 0},
        ]}));
        assert!(
            out_of_order.err().unwrap().contains(
                "atmosphere level 2 of 2 has a pressure no lower than the level below it"
            )
        );
    }

    #[test]
    fn refuses_wind_levels_as_the_facade_does() {
        let level = |altitude: Value| json!({"altitude": altitude, "speed": 3, "direction": 1, "stddev": 0});
        assert_eq!(
            read_back(json!({"windLevels": [level(json!(0))]})).1,
            vec![[0.0, 3.0, 1.0, 0.0]]
        );
        let refused = |levels: Vec<Value>| setup(json!({ "windLevels": levels })).err().unwrap();
        assert!(
            refused(vec![level(Value::Null)]).contains("wind level 1 of 1 has no usable altitude")
        );
        assert!(refused(vec![level(json!(10)), level(json!(10))]).contains(
            "wind levels repeat the altitude 10.0 m (level 2); each level needs its own altitude"
        ));
        assert!(refused(vec![level(json!(1e7)), level(json!(1e7))])
            .contains("wind levels repeat the altitude 1.0E7 m (level 2); each level needs its own altitude"));
    }

    #[test]
    fn reads_expressions_after_the_facade_checks_and_refuses_unknown_modes() {
        let expressions = json!([{"symbol": "x", "name": "x", "unit": "", "expression": "t"}]);
        let list = setup(json!({ "expressions": expressions }))
            .unwrap()
            .expressions
            .unwrap()
            .list;
        assert_eq!(Value::Array(list), expressions);
        assert!(setup(json!({})).unwrap().expressions.is_none());
        let refused = |o: Value| setup(o).err().unwrap();
        assert!(
            refused(json!({"expressions": expressions, "stepper": "euler"}))
                .contains("Unknown stepper")
        );
        assert!(
            refused(json!({
                "expressions": expressions,
                "windLevels": [{"altitude": null, "speed": 1, "direction": 0, "stddev": 0}],
            }))
            .contains("wind level 1 of 1 has no usable altitude")
        );
        assert_eq!(
            refused(json!({"stepper": "euler"})),
            "Unknown stepper: euler (expected rk4 or rk6)"
        );
        assert_eq!(
            refused(json!({"series": "some"})),
            "Unknown series mode: some"
        );
        assert_eq!(read_back(json!({"stepper": "RK6"})).0.stepper, STEPPER_RK6);
        assert_eq!(
            read_back(json!({"guideAwareRodClearance": true}))
                .0
                .guide_aware,
            1
        );
    }

    #[test]
    fn writes_the_rail_exit_probe_on_a_rod_no_flight_clears_for_at_most_a_minute() {
        assert!(setup(json!({})).unwrap().probe.is_none());
        assert!(
            setup(json!({"railExitMinSpeed": 0}))
                .unwrap()
                .probe
                .is_none()
        );
        let s =
            setup(json!({"railExitMinSpeed": 15, "maxTime": 30, "launchRodLength": 2})).unwrap();
        let (options, probe) = (header(&s.options), header(s.probe.as_deref().unwrap()));
        assert!(options.rail_probe_speed.is_nan());
        assert_eq!(options.rod_length, 2.0);
        assert_eq!(probe.rail_probe_speed, 15.0);
        assert_eq!(probe.rod_length, 1e6);
        assert_eq!(probe.max_time, 30.0);
        let minute = setup(json!({"railExitMinSpeed": 15})).unwrap();
        assert_eq!(header(minute.probe.as_deref().unwrap()).max_time, 60.0);
    }

    #[test]
    fn reads_either_table_in_the_order_given_drag_first() {
        let s = setup(json!({
            "dragLookup": ["Mach;CD", "# a comment row", "", "0.5;0.4", "0;0.6"],
            "stabilityLookup": ["MACH,Angle Of Attack,Cn,Cm,Cp", "0,0,0,0,0.5", "0,10,1.8,34.6,0.5"],
        }))
        .unwrap();
        let o = header(&s.options);
        assert_eq!(
            [
                o.drag_row_count,
                o.drag_has_aoa,
                o.stability_row_count,
                o.stability_has_aoa
            ],
            [2, 0, 2, 1]
        );
        let rows: Vec<[f64; 5]> = (size_of::<FlightOptions>()..s.options.len())
            .step_by(size_of::<FlightTableRow>())
            .map(|at| {
                let r: FlightTableRow = read_at(&s.options, at).unwrap();
                [r.mach, r.aoa, r.a, r.b, r.c]
            })
            .collect();
        assert_eq!(
            rows,
            vec![
                [0.5, 0.0, 0.4, 0.0, 0.0],
                [0.0, 0.0, 0.6, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.5],
                [0.0, 10.0, 1.8, 34.6, 0.5]
            ]
        );
        // The separator comes from the first row given, a comment row or not.
        assert!(
            setup(json!({"dragLookup": ["#;;", "mach,cd", "0,1"]}))
                .err()
                .unwrap()
                .starts_with("dragLookup: Lookup table header must contain a 'mach' column.")
        );
    }

    #[test]
    fn refuses_a_table_as_csv_mach_aoa_lookup_does() {
        let refusals = [
            (
                json!({"dragLookup": ["mach,cn", "0,0.5"]}),
                "dragLookup: Lookup table header missing required column 'cd'.",
            ),
            (
                json!({"stabilityLookup": ["mach,cn,cm", "0,1,2"]}),
                "stabilityLookup: Lookup table header missing required column 'cp'.",
            ),
            (
                json!({"dragLookup": ["", "# only a comment"]}),
                "dragLookup: Lookup table is missing a header row",
            ),
            (
                json!({"dragLookup": ["mach,cd"]}),
                "dragLookup: No lookup data added",
            ),
            (
                json!({"dragLookup": ["mach,cd", "0.1"]}),
                "dragLookup: Row missing value for column 'cd'",
            ),
            (
                json!({"dragLookup": ["mach,cd", "0.1, abc "]}),
                "dragLookup: Illegal numeric value 'abc' in column 'cd'",
            ),
            (
                json!({"dragLookup": ["mach,aoa,cd", "x,0,1"]}),
                "dragLookup: Illegal numeric value 'x' in column 'mach'",
            ),
        ];
        for (o, message) in refusals {
            let refused = setup(o.clone()).err().unwrap();
            assert!(refused.starts_with(message), "{o}: {refused}");
        }
    }
}
