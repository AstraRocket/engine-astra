//! The kernel's flight answer shaped as the facade's FlightResult: OpenRocketEngine.flightDataToJson's first branch's
//! summary, events and series, every branch when there are more than one, and the flight's warnings with their texts,
//! NaN and infinity written as JSON null. A flight the kernel stops fails with the message OpenRocket's exception
//! gives.
use super::setup::{FlightExpressions, SeriesMode};
use crate::bytes::read_at;
use crate::front::aero::units::{degree_text, velocity_text};
use crate::front::text::java_double;
use crate::layout::{
    ABORT_ACTIVE_LENGTH_ZERO, ABORT_ACTIVE_MASS_ZERO, ABORT_DEPLOY_UNDER_THRUST,
    ABORT_NO_ACTIVE_STAGES, ABORT_NO_CP, ABORT_NO_LIFTOFF, ABORT_NO_MOTORS_DEFINED,
    ABORT_NO_MOTORS_FIRED, ABORT_TUMBLE_UNDER_THRUST, END_ABORT, END_GROUND, END_MAX_TIME,
    FAIL_BACKWARDS, FAIL_COAST, FAIL_EXTENSION, FAIL_NAN_ACCELERATION,
    FAIL_NAN_ANGULAR_ACCELERATION, FAIL_NAN_MOTOR_CG, FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA,
    FAIL_NAN_MOTOR_ROTATIONAL_INERTIA, FAIL_NAN_PRESSURE, FAIL_NAN_RESULT, FAIL_NAN_ROTATION,
    FAIL_NAN_STRUCTURE_CG, FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA,
    FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA, FAIL_NAN_TEMPERATURE, FAIL_NAN_THRUST,
    FAIL_NAN_TIME_STEP, FAIL_NAN_VELOCITY, FAIL_NAN_WIND, FAIL_VALUES_TOO_LARGE, FlightBranchRow,
    FlightEventRow, FlightHeader, FlightRow, FlightWarningRow, MassBody, SOURCE_DEVICE,
    SOURCE_MOUNT, SOURCE_ROCKET, SOURCE_STAGE, STATUS_FLIGHT_FAILED, STATUS_OK,
    WARN_DROGUE_WITHOUT_MAIN, WARN_EARLY_SEPARATION, WARN_EMPTY_BRANCH, WARN_EVENT_AFTER_LANDING,
    WARN_LARGE_AOA, WARN_LISTED, WARN_MAIN_HIGH_SPEED, WARN_MAIN_LOW_SPEED,
    WARN_NO_RECOVERY_DEVICE, WARN_RECOVERY_HIGH_SPEED, WARN_RECOVERY_LAUNCH_ROD,
    WARN_SEPARATION_ORDER, WARN_SEPARATION_UNDER_THRUST,
};
use core::mem::size_of;
use serde_json::{Map, Value, json};

/// One branch of the kernel's answer: its row, its points, its events and its expressions' values, one column each.
pub struct BranchOutput {
    pub branch: FlightBranchRow,
    pub rows: Vec<FlightRow>,
    pub events: Vec<FlightEventRow>,
    pub expressions: Vec<Vec<f64>>,
}

pub struct FlightOutput {
    pub header: FlightHeader,
    pub branches: Vec<BranchOutput>,
    pub warnings: Vec<FlightWarningRow>,
}

/// Why the kernel did not answer: a refusal (its status), or a flight it stopped (its failure and what it printed).
pub enum FlightStopped {
    Refused(u32),
    Failed(u32, [f64; 4]),
}

fn rows<T: Copy>(bytes: &[u8], at: &mut usize, n: usize) -> Vec<T> {
    let out = (0..n)
        .map(|i| read_at::<T>(bytes, *at + i * size_of::<T>()).expect("a kernel answer row"))
        .collect();
    *at += n * size_of::<T>();
    out
}

/// The kernel's answer (crate::flight) read back: the header, then each branch's rows, events and expression values.
pub fn read_flight(bytes: &[u8]) -> Result<FlightOutput, FlightStopped> {
    let header: FlightHeader = read_at(bytes, 0).ok_or(FlightStopped::Refused(u32::MAX))?;
    if header.status == STATUS_FLIGHT_FAILED {
        return Err(FlightStopped::Failed(
            header.failure,
            [
                header.failure_x,
                header.failure_y,
                header.failure_z,
                header.failure_w,
            ],
        ));
    }
    if header.status != STATUS_OK {
        return Err(FlightStopped::Refused(header.status));
    }
    let mut at = size_of::<FlightHeader>();
    let branch_rows: Vec<FlightBranchRow> = rows(bytes, &mut at, header.branch_count as usize);
    let points: Vec<Vec<FlightRow>> = branch_rows
        .iter()
        .map(|b| rows(bytes, &mut at, b.row_count as usize))
        .collect();
    let events: Vec<Vec<FlightEventRow>> = branch_rows
        .iter()
        .map(|b| rows(bytes, &mut at, b.event_count as usize))
        .collect();
    let warnings = rows(bytes, &mut at, header.warning_count as usize);
    let n = header.expression_count as usize;
    let mut branches = Vec::new();
    for ((branch, rows), events) in branch_rows.into_iter().zip(points).zip(events) {
        let mut expressions = vec![vec![0.0; branch.row_count as usize]; n];
        for r in 0..branch.row_count as usize {
            for column in expressions.iter_mut() {
                column[r] = read_at::<f64>(bytes, at).expect("an expression value");
                at += 8;
            }
        }
        branches.push(BranchOutput {
            branch,
            rows,
            events,
            expressions,
        });
    }
    Ok(FlightOutput {
        header,
        branches,
        warnings,
    })
}

/// Formatter's %.5f: the shortest decimal that reads back as the value (Double.toString's digits), rounded half up to
/// five places.
fn java_fixed5(v: f64) -> String {
    if v.is_nan() {
        return "NaN".to_string();
    }
    if v.is_infinite() {
        return if v > 0.0 { "Infinity" } else { "-Infinity" }.to_string();
    }
    let negative = v.is_sign_negative();
    let text = format!("{:e}", v.abs());
    let (mantissa, exponent) = text.split_once('e').unwrap();
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let point = exponent.parse::<i64>().unwrap() + 1;
    let (whole, fraction) = if point > 0 {
        let p = point as usize;
        let mut whole: String = digits.chars().take(p).collect();
        while whole.len() < p {
            whole.push('0');
        }
        (whole, digits.chars().skip(p).collect::<String>())
    } else {
        ("0".to_string(), "0".repeat((-point) as usize) + &digits)
    };
    let mut five: String = fraction.chars().take(5).collect();
    while five.len() < 5 {
        five.push('0');
    }
    let mut scaled: Vec<u8> = (whole + &five).bytes().map(|b| b - b'0').collect();
    if fraction.chars().nth(5).unwrap_or('0') >= '5' {
        let mut i = scaled.len();
        loop {
            if i == 0 {
                scaled.insert(0, 1);
                break;
            }
            i -= 1;
            if scaled[i] == 9 {
                scaled[i] = 0;
            } else {
                scaled[i] += 1;
                break;
            }
        }
    }
    // BigInt's toString: no leading zeros, then padded to six digits.
    let start = scaled
        .iter()
        .position(|&d| d != 0)
        .unwrap_or(scaled.len() - 1);
    let mut text: String = scaled[start..].iter().map(|d| (b'0' + d) as char).collect();
    while text.len() < 6 {
        text.insert(0, '0');
    }
    let (int, frac) = text.split_at(text.len() - 5);
    format!("{}{int}.{frac}", if negative { "-" } else { "" })
}

/// The translator's text of a key: a bare DebugTranslator writes the key in brackets.
fn tr(key: &str) -> String {
    format!("[{key}]")
}

/// The message of the exception OpenRocket's flight throws where the kernel stopped it (FAIL_*), from the value or
/// vector the kernel printed and the weight of a coordinate it printed. `structures` is each stage set's structure as
/// compiled, in the flight model's set order: a NaN in the structure's CG prints the CG of the set the kernel names.
pub fn failure_message(
    failure: u32,
    [x, y, z, w]: [f64; 4],
    structures: &[Option<MassBody>],
) -> String {
    let fixed = java_fixed5;
    // Coordinate.toString of a vector the check printed: String.format("(%.5f,%.5f,%.5f)"), with ",w=%.5f" before the
    // parenthesis when the weight is above zero.
    let coordinate = |cx: f64, cy: f64, cz: f64, w: f64| {
        format!(
            "({},{},{}{})",
            fixed(cx),
            fixed(cy),
            fixed(cz),
            if w > 0.0 {
                format!(",w={}", fixed(w))
            } else {
                String::new()
            }
        )
    };
    // AbstractSimulationStepper.checkNaN throws a BugException, whose message starts "BUG: ".
    let nan = |what: &str, vector: Option<String>| {
        format!(
            "BUG: Simulation resulted in not-a-number (NaN) value for {what}, please report a bug{}",
            match vector {
                None => ".".to_string(),
                Some(v) => format!(", c={v}"),
            }
        )
    };
    let xyz = coordinate(x, y, z, 0.0);
    match failure {
        FAIL_NAN_RESULT => tr("BasicEventSimulationEngine.error.NaNResult"),
        FAIL_VALUES_TOO_LARGE => tr("error.valuesTooLarge"),
        FAIL_BACKWARDS => format!("Stepping backwards in time, timestep={}", java_double(x)),
        FAIL_NAN_PRESSURE => nan("conditions.getPressure()", None),
        FAIL_NAN_TEMPERATURE => nan("conditions.getTemperature()", None),
        FAIL_NAN_THRUST => nan("thrust", None),
        FAIL_NAN_TIME_STEP => nan("store.timeStep", None),
        FAIL_NAN_WIND => nan("wind", Some(xyz)),
        FAIL_NAN_ACCELERATION => nan("params.a", Some(xyz)),
        FAIL_NAN_ANGULAR_ACCELERATION => nan("params.ra", Some(xyz)),
        FAIL_NAN_VELOCITY => nan("params.v", Some(xyz)),
        FAIL_NAN_ROTATION => nan("params.rv", Some(xyz)),
        FAIL_NAN_STRUCTURE_CG => {
            // The kernel names the stage set in x; its structure's CG is a Coordinate weighted by the mass.
            let set = if x >= 0.0 && x.fract() == 0.0 {
                Some(x as usize)
            } else {
                None
            };
            let cg = match set.and_then(|i| structures.get(i).copied().flatten()) {
                Some(s) => coordinate(s.x, s.y, s.z, s.mass),
                None => xyz,
            };
            nan("structureMass.getCenterOfMass()", Some(cg))
        }
        FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA => {
            nan("structureMass.getLongitudinalInertia()", None)
        }
        FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA => nan("structureMass.getRotationalInertia()", None),
        // The motors' CG, a Coordinate weighted by their mass.
        FAIL_NAN_MOTOR_CG => nan("motorMass.getCenterOfMass()", Some(coordinate(x, y, z, w))),
        FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA => nan("motorMass.getLongitudinalInertia()", None),
        FAIL_NAN_MOTOR_ROTATIONAL_INERTIA => nan("motorMass.getRotationalInertia()", None),
        // The facade's CoastFailureProbe.MESSAGE: OpenRocket itself stops on a NullPointerException.
        FAIL_EXTENSION => "Simulation failed: an extension stopped the flight".to_string(),
        FAIL_COAST => "Simulation failed: OpenRocket could not estimate the coast to apogee after a recovery device \
                       deployed before apogee (desktop OpenRocket stops here with a NullPointerException)"
            .to_string(),
        _ => format!("astra kernel stopped the flight (failure {failure})"),
    }
}

/// FlightEvent.Type by its ordinal.
const EVENT_TYPES: [&str; 16] = [
    "LAUNCH",
    "IGNITION",
    "LIFTOFF",
    "LAUNCHROD",
    "BURNOUT",
    "EJECTION_CHARGE",
    "STAGE_SEPARATION",
    "APOGEE",
    "RECOVERY_DEVICE_DEPLOYMENT",
    "GROUND_HIT",
    "SIMULATION_END",
    "ALTITUDE",
    "TUMBLE",
    "SIM_WARN",
    "SIM_ABORT",
    "EXCEPTION",
];

type Column = fn(&FlightRow) -> f64;

/// FlightRow's columns by the series key flightDataToJson writes: the named channels, then each type's symbol.
/// computationTime is no series: OpenRocketEngine.appendBranchSeries leaves TYPE_COMPUTATION_TIME out.
const SERIES_KEYS: [(&str, Column); 70] = [
    ("time", |r| r.time),
    ("altitude", |r| r.altitude),
    ("velocity", |r| r.velocity_total),
    ("acceleration", |r| r.acceleration_total),
    ("mass", |r| r.mass),
    ("thrust", |r| r.thrust_force),
    ("drag", |r| r.drag_force),
    ("mach", |r| r.mach_number),
    ("stability", |r| r.stability),
    ("cpLocation", |r| r.cp_location),
    ("cgLocation", |r| r.cg_location),
    ("aoa", |r| r.aoa),
    ("ha", |r| r.altitude_above_sea),
    ("Vz", |r| r.velocity_z),
    ("Az", |r| r.acceleration_z),
    ("Ax", |r| r.acceleration_x),
    ("Ay", |r| r.acceleration_y),
    ("Abx", |r| r.acceleration_body_x),
    ("Aby", |r| r.acceleration_body_y),
    ("Abz", |r| r.acceleration_body_z),
    ("Px", |r| r.position_x),
    ("Py", |r| r.position_y),
    ("Pl", |r| r.position_xy),
    ("θl", |r| r.position_direction),
    ("Vl", |r| r.velocity_xy),
    ("Al", |r| r.acceleration_xy),
    ("φ", |r| r.latitude),
    ("λ", |r| r.longitude),
    ("dΦ", |r| r.roll_rate),
    ("dθ", |r| r.pitch_rate),
    ("dΨ", |r| r.yaw_rate),
    ("Θ", |r| r.orientation_theta),
    ("Φ", |r| r.orientation_phi),
    ("mp", |r| r.motor_mass),
    ("Il", |r| r.longitudinal_inertia),
    ("Ir", |r| r.rotational_inertia),
    ("g", |r| r.gravity),
    ("ζ", |r| r.damping_ratio),
    ("ωn", |r| r.natural_frequency),
    ("Fta", |r| r.thrust_correction),
    ("Twr", |r| r.thrust_weight_ratio),
    ("Cd", |r| r.drag_coeff),
    ("Cdf", |r| r.friction_drag_coeff),
    ("Cdp", |r| r.pressure_drag_coeff),
    ("Cdb", |r| r.base_drag_coeff),
    ("Cda", |r| r.axial_drag_coeff),
    ("Cn", |r| r.normal_force_coeff),
    ("CNα", |r| r.cna),
    ("Cθ", |r| r.pitch_moment_coeff),
    ("CτΨ", |r| r.yaw_moment_coeff),
    ("Cτs", |r| r.side_force_coeff),
    ("CτΦ", |r| r.roll_moment_coeff),
    ("CfΦ", |r| r.roll_forcing_coeff),
    ("CζΦ", |r| r.roll_damping_coeff),
    ("Cζθ", |r| r.pitch_damping_moment_coeff),
    ("Cdm", |r| r.damping_moment_coeff),
    ("Cdm_aero", |r| r.damping_moment_coeff_aerodynamic),
    ("Cdm_prop", |r| r.damping_moment_coeff_propulsive),
    ("Ccm", |r| r.corrective_moment_coeff),
    ("Vw", |r| r.wind_velocity),
    ("θw", |r| r.wind_direction),
    ("T", |r| r.air_temperature),
    ("P", |r| r.air_pressure),
    ("ρ", |r| r.air_density),
    ("Vs", |r| r.speed_of_sound),
    ("R", |r| r.reynolds_number),
    ("Lr", |r| r.reference_length),
    ("Ar", |r| r.reference_area),
    ("dt", |r| r.time_step),
    ("Ac", |r| r.coriolis_acceleration),
];

/// The named channels.
const NAMED: usize = 12;

/// Every series key a point has, in the order `series_values` writes them.
pub fn series_keys() -> impl Iterator<Item = &'static str> {
    SERIES_KEYS.iter().map(|(key, _)| *key)
}

/// A point's value of each series in `series_keys`' order, NaN for one not finite, as a series holds it.
pub fn series_values(row: &FlightRow, out: &mut Vec<f64>) {
    out.clear();
    out.extend(SERIES_KEYS.iter().map(|(_, read)| {
        let v = read(row);
        if v.is_finite() { v } else { f64::NAN }
    }));
}

/// A named channel's series key (time, altitude, and the rest): one the host's backends hand on with NaN for a missing
/// value, where every other series has null.
pub fn is_named_series(key: &str) -> bool {
    SERIES_KEYS[..NAMED].iter().any(|(k, _)| *k == key)
}
/// The symbols flightDataToJson's summary mode keeps beside the named channels.
const SUMMARY_SYMBOLS: [&str; 5] = ["Pl", "θl", "Px", "Py", "dΦ"];
/// The FlightDataTypes DataStore stores only once the launch guide is cleared (the CP and the force and moment
/// coefficients): a branch that never stored them past the guide has no such type, whose named channel is then empty
/// and whose symbol is left out.
const PAST_GUIDE: [&str; 11] = [
    "cpLocation",
    "stability",
    "CNα",
    "Cn",
    "Cτs",
    "CτΦ",
    "CfΦ",
    "CζΦ",
    "Cζθ",
    "Cθ",
    "CτΨ",
];

/// A part an event or warning names: its name and, for a part from the host's tree, its id.
#[derive(Clone, Debug)]
pub struct EventSource {
    pub name: String,
    pub id: Option<String>,
}

/// A warning of the front end's list, as the facade writes it.
#[derive(Clone, Debug)]
pub struct ListedWarning {
    pub key: String,
    pub text: String,
    pub priority: &'static str,
    pub source_ids: Vec<String>,
}

/// Who the kernel's sources are: the rocket, each motor's mount, each stage by number, each recovery device by
/// recovery id, and each warning of the front end's list.
pub struct FlightSources<'a> {
    pub rocket: String,
    pub mounts: Vec<EventSource>,
    pub stages: Vec<EventSource>,
    pub devices: Vec<EventSource>,
    pub listed: &'a dyn Fn(u32) -> Result<ListedWarning, String>,
}

/// A flight shaped for the host: the answer's JSON, each of its series a column of `columns` that the JSON names by
/// `{"$f64": [start, length, missing]}`, as the loader reads it (kernel/src/api.rs). No point of a series is ever a JSON
/// value: a full flight holds tens of thousands of them.
#[derive(Debug)]
pub struct ShapedFlight {
    pub json: Value,
    pub columns: Vec<f64>,
}

impl ShapedFlight {
    /// The facade's FlightResult as one JSON value, each column written out with NaN and infinity as null: what the
    /// native tests hold to engine-java's answer.
    pub fn expanded(&self) -> Value {
        fn expand(v: &Value, columns: &[f64]) -> Value {
            match v {
                Value::Array(a) => Value::Array(a.iter().map(|x| expand(x, columns)).collect()),
                Value::Object(o) => match o.get("$f64").and_then(Value::as_array) {
                    Some(at) if o.len() == 1 => {
                        let n = |i: usize| at.get(i).and_then(Value::as_u64).unwrap_or(0) as usize;
                        let (start, length) = (n(0), n(1));
                        Value::Array(
                            columns[start..start + length]
                                .iter()
                                .map(|&x| number(x))
                                .collect(),
                        )
                    }
                    _ => Value::Object(
                        o.iter()
                            .map(|(k, x)| (k.clone(), expand(x, columns)))
                            .collect(),
                    ),
                },
                other => other.clone(),
            }
        }
        expand(&self.json, &self.columns)
    }
}

/// One series written into the flight's columns, each finite value as it is and NaN for the rest, and the reference
/// the JSON holds in its place: the loader hands a named channel's NaN on as NaN and any other series' as null, as the
/// host's backends do.
fn column(columns: &mut Vec<f64>, key: &str, values: impl Iterator<Item = f64>) -> Value {
    let start = columns.len();
    columns.extend(values.map(|v| if v.is_finite() { v } else { f64::NAN }));
    json!({ "$f64": [start, columns.len() - start, u32::from(is_named_series(key))] })
}

/// The facade writes NaN and infinity as JSON null.
fn number(v: f64) -> Value {
    if v.is_finite() { json!(v) } else { Value::Null }
}

pub(crate) fn event(e: &FlightEventRow, who: &FlightSources) -> Value {
    let mut out = Map::new();
    out.insert(
        "type".into(),
        json!(
            EVENT_TYPES
                .get(e.kind as usize)
                .copied()
                .unwrap_or("EXCEPTION")
        ),
    );
    out.insert("time".into(), number(e.time));
    let i = e.index as usize;
    let source = match e.source {
        SOURCE_ROCKET => Some(EventSource {
            name: who.rocket.clone(),
            id: None,
        }),
        SOURCE_MOUNT => who.mounts.get(i).cloned(),
        SOURCE_STAGE => who.stages.get(i).cloned(),
        SOURCE_DEVICE => who.devices.get(i).cloned(),
        _ => None,
    };
    if let Some(s) = source {
        out.insert("source".into(), json!(s.name));
        if let Some(id) = s.id {
            out.insert("sourceId".into(), json!(id));
        }
    }
    Value::Object(out)
}

/// A branch's name: its stage's, or the engine's name for a branch with no active stage.
pub(crate) fn branch_name(stage: u32, who: &FlightSources) -> String {
    who.stages.get(stage as usize).map_or_else(
        || tr("BasicEventSimulationEngine.nullBranchName"),
        |s| s.name.clone(),
    )
}

/// A warning of a speed at deployment, named for the device.
fn speed_warning(key: &str, w: &FlightWarningRow, who: &FlightSources) -> (String, Vec<String>) {
    let device = who.devices.get(w.source as usize);
    let base = tr(&format!("Warning.{key}"));
    let text = if w.value.is_nan() {
        base
    } else {
        format!("{base} ({})", velocity_text(w.value))
    };
    match device {
        None => (text, Vec::new()),
        Some(d) => (
            format!("{text}:  \"{}\"", d.name),
            d.id.iter().cloned().collect(),
        ),
    }
}

/// One warning of the flight's WarningSet as OpenRocketEngine.appendWarnings writes it: its key (warningKey), its
/// toString, its priority and its sources' node ids.
fn warning(w: &FlightWarningRow, who: &FlightSources) -> Result<ListedWarning, String> {
    let fixed = |key: &str, priority: &'static str| ListedWarning {
        key: key.to_string(),
        text: tr(&format!("Warning.{key}")),
        priority,
        source_ids: Vec::new(),
    };
    Ok(match w.kind {
        WARN_LISTED => (who.listed)(w.source)?,
        WARN_NO_RECOVERY_DEVICE => fixed("NO_RECOVERY_DEVICE", "HIGH"),
        WARN_DROGUE_WITHOUT_MAIN => fixed("RECOVERY_DROGUE_NO_MAIN", "HIGH"),
        WARN_SEPARATION_ORDER => fixed("SEPARATION_ORDER", "NORMAL"),
        WARN_EARLY_SEPARATION => fixed("EARLY_SEPARATION", "HIGH"),
        // astra's own check: OpenRocket does not warn of it.
        WARN_SEPARATION_UNDER_THRUST => fixed("SEPARATION_UNDER_THRUST", "HIGH"),
        WARN_RECOVERY_LAUNCH_ROD => fixed("RECOVERY_LAUNCH_ROD", "HIGH"),
        WARN_LARGE_AOA => ListedWarning {
            key: "LargeAOA".into(),
            text: if w.value.is_nan() {
                tr("Warning.LargeAOA.str1")
            } else {
                format!("{}{})", tr("Warning.LargeAOA.str2"), degree_text(w.value))
            },
            priority: "LOW",
            source_ids: Vec::new(),
        },
        WARN_RECOVERY_HIGH_SPEED => {
            let (text, source_ids) = speed_warning("RECOVERY_HIGH_SPEED", w, who);
            ListedWarning {
                key: "HighSpeedDeployment".into(),
                text,
                priority: "NORMAL",
                source_ids,
            }
        }
        WARN_MAIN_HIGH_SPEED => {
            let (text, source_ids) = speed_warning("RECOVERY_MAIN_HIGH_SPEED", w, who);
            ListedWarning {
                key: "RECOVERY_MAIN_HIGH_SPEED".into(),
                text,
                priority: "NORMAL",
                source_ids,
            }
        }
        WARN_MAIN_LOW_SPEED => {
            let (text, source_ids) = speed_warning("RECOVERY_MAIN_LOW_SPEED", w, who);
            ListedWarning {
                key: "RECOVERY_MAIN_LOW_SPEED".into(),
                text,
                priority: "NORMAL",
                source_ids,
            }
        }
        WARN_EVENT_AFTER_LANDING => ListedWarning {
            key: "EventAfterLanding".into(),
            text: format!(
                "{}{}",
                tr("Warning.EVENT_AFTER_LANDING"),
                tr(&format!(
                    "FlightEvent.Type.{}",
                    EVENT_TYPES
                        .get(w.source as usize)
                        .copied()
                        .unwrap_or("EXCEPTION")
                ))
            ),
            priority: "HIGH",
            source_ids: Vec::new(),
        },
        WARN_EMPTY_BRANCH => ListedWarning {
            key: "EMPTY_BRANCH".into(),
            text: format!(
                "{}:  \"{}\"",
                tr("Warning.EMPTY_BRANCH"),
                branch_name(w.source, who)
            ),
            priority: "NORMAL",
            source_ids: Vec::new(),
        },
        other => {
            return Err(format!(
                "astra kernel reported an unknown warning kind {other}"
            ));
        }
    })
}

/// One branch's series as flightDataToJson writes them, each a column of `columns`; the custom expressions' last, keyed
/// `$` and the symbol.
fn series_of(
    b: &BranchOutput,
    mode: SeriesMode,
    symbols: &[String],
    columns: &mut Vec<f64>,
) -> Value {
    let mut series = Map::new();
    // Past the guide the CP is always stored, a number even for a fresh AerodynamicForces.
    let past_guide = b.rows.iter().any(|r| !r.cp_location.is_nan());
    for (i, (key, read)) in SERIES_KEYS.iter().enumerate() {
        if i >= NAMED && mode == SeriesMode::Summary && !SUMMARY_SYMBOLS.contains(key) {
            continue;
        }
        if !past_guide && PAST_GUIDE.contains(key) {
            if i < NAMED {
                series.insert((*key).into(), column(columns, key, core::iter::empty()));
            }
            continue;
        }
        series.insert((*key).into(), column(columns, key, b.rows.iter().map(read)));
    }
    // Each expression calculated, in list order: no series in a branch the listener never ran in.
    if b.branch.expressions == 1 {
        for (k, symbol) in symbols.iter().enumerate() {
            let values = b.expressions.get(k).map_or(&[][..], |c| &c[..]);
            let key = format!("${symbol}");
            let at = column(columns, &key, values.iter().copied());
            series.insert(key, at);
        }
    }
    Value::Object(series)
}

/// SimulationAbort.Cause by the kernel's ABORT_* code.
fn abort_name(cause: u32) -> String {
    match cause {
        ABORT_NO_MOTORS_DEFINED => "NO_MOTORS_DEFINED",
        ABORT_NO_LIFTOFF => "NO_LIFTOFF",
        ABORT_NO_MOTORS_FIRED => "NO_MOTORS_FIRED",
        ABORT_ACTIVE_LENGTH_ZERO => "ACTIVE_LENGTH_ZERO",
        ABORT_NO_CP => "NO_CP",
        ABORT_ACTIVE_MASS_ZERO => "ACTIVE_MASS_ZERO",
        ABORT_TUMBLE_UNDER_THRUST => "TUMBLE_UNDER_THRUST",
        ABORT_DEPLOY_UNDER_THRUST => "DEPLOY_UNDER_THRUST",
        ABORT_NO_ACTIVE_STAGES => "NO_ACTIVE_STAGES",
        other => return other.to_string(),
    }
    .to_string()
}

/// Where and why a flight or one of its branches stopped.
fn stop_of(end: u32, time: f64) -> (&'static str, f64) {
    let reason = match end {
        END_GROUND => "ground",
        END_MAX_TIME => "maxTime",
        END_ABORT => "abort",
        _ => "abort",
    };
    (reason, time)
}

fn stop_value(end: u32, time: f64, abort_cause: u32) -> Value {
    let (reason, time) = stop_of(end, time);
    let mut out = Map::new();
    out.insert("reason".into(), json!(reason));
    out.insert("time".into(), number(time));
    if reason == "abort" {
        out.insert("abortCause".into(), json!(abort_name(abort_cause)));
    }
    Value::Object(out)
}

/// The kernel's answer as the facade's FlightResult (flightDataToJson), with the rail exit probe's rod length (NaN for
/// none) when one was asked for; then the host's `expressions` list and astra's own `end` and `branchEnds`. The first
/// branch's series are written once: the flight's own `series` and its first branch's name the same columns.
pub fn shape_flight(
    out: &FlightOutput,
    who: &FlightSources,
    mode: SeriesMode,
    rail_length: Option<f64>,
    expressions: Option<&FlightExpressions>,
) -> Result<ShapedFlight, String> {
    let symbols: &[String] = expressions.map_or(&[], |e| &e.symbols);
    let h = &out.header;
    if out.branches.is_empty() {
        return Err("astra kernel answered a flight with no branch".into());
    }
    let mut columns = Vec::new();
    let mut shaped_branches = Vec::new();
    for b in &out.branches {
        let mut m = Map::new();
        m.insert("name".into(), json!(branch_name(b.branch.stage, who)));
        // A SIM_WARN names no source; its row names its warning.
        m.insert(
            "events".into(),
            Value::Array(b.events.iter().map(|e| event(e, who)).collect()),
        );
        m.insert("series".into(), series_of(b, mode, symbols, &mut columns));
        shaped_branches.push(Value::Object(m));
    }
    // The WarningSet holds an EMPTY_BRANCH once per text.
    let mut warnings = Vec::new();
    let mut texts: Vec<String> = Vec::new();
    let mut messages = Vec::new();
    for w in &out.warnings {
        let s = warning(w, who)?;
        if w.kind == WARN_EMPTY_BRANCH {
            if texts.contains(&s.text) {
                continue;
            }
            texts.push(s.text.clone());
        }
        let mut entry = Map::new();
        entry.insert("key".into(), json!(s.key));
        entry.insert("message".into(), json!(s.text));
        entry.insert("priority".into(), json!(s.priority));
        if !s.source_ids.is_empty() {
            entry.insert("sourceIds".into(), json!(s.source_ids));
        }
        messages.push(json!(s.text));
        warnings.push(Value::Object(entry));
    }
    let series = shaped_branches[0]["series"].clone();
    let mut summary = Map::new();
    summary.insert("maxAltitude".into(), number(h.max_altitude));
    summary.insert("maxVelocity".into(), number(h.max_velocity));
    summary.insert("maxAcceleration".into(), number(h.max_acceleration));
    summary.insert("maxMachNumber".into(), number(h.max_mach));
    summary.insert("timeToApogee".into(), number(h.time_to_apogee));
    summary.insert("flightTime".into(), number(h.flight_time));
    summary.insert("groundHitVelocity".into(), number(h.ground_hit_velocity));
    summary.insert("launchRodVelocity".into(), number(h.launch_rod_velocity));
    summary.insert("deploymentVelocity".into(), number(h.deployment_velocity));
    summary.insert("optimumDelay".into(), number(h.optimum_delay));
    // No key means not asked; null means no rod is long enough.
    if let Some(rail) = rail_length {
        summary.insert("railLengthNeeded".into(), number(rail));
    }
    let mut result = Map::new();
    result.insert("summary".into(), Value::Object(summary));
    result.insert("warnings".into(), Value::Array(warnings));
    result.insert("warningTexts".into(), Value::Array(messages));
    result.insert("events".into(), shaped_branches[0]["events"].clone());
    result.insert("series".into(), series.clone());
    if shaped_branches.len() > 1 {
        result.insert("branches".into(), Value::Array(shaped_branches));
    }
    // The host's OpenRocket backend: the expressions the first branch recorded, each symbol once.
    if let Some(e) = expressions {
        let mut listed: Vec<Value> = Vec::new();
        let mut seen: Vec<&str> = Vec::new();
        for spec in &e.list {
            let symbol = spec.get("symbol").and_then(Value::as_str).unwrap_or("");
            if seen.contains(&symbol) {
                continue;
            }
            seen.push(symbol);
            let recorded = series.get(format!("${symbol}")).is_some();
            if !recorded {
                continue;
            }
            let mut m = Map::new();
            for k in ["symbol", "name", "unit"] {
                if let Some(v) = spec.get(k) {
                    m.insert(k.into(), v.clone());
                }
            }
            listed.push(Value::Object(m));
        }
        result.insert("expressions".into(), Value::Array(listed));
    }
    result.insert("end".into(), stop_value(h.end, h.end_time, h.abort_cause));
    result.insert(
        "branchEnds".into(),
        Value::Array(
            out.branches
                .iter()
                .map(|b| stop_value(b.branch.end, b.branch.end_time, b.branch.abort_cause))
                .collect(),
        ),
    );
    Ok(ShapedFlight {
        json: Value::Object(result),
        columns,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed5_rounds_half_up_on_the_shortest_digits() {
        assert_eq!(java_fixed5(0.0), "0.00000");
        assert_eq!(java_fixed5(-0.0), "-0.00000");
        assert_eq!(java_fixed5(1.000005), "1.00001");
        assert_eq!(java_fixed5(123.4), "123.40000");
        assert_eq!(java_fixed5(9.999995), "10.00000");
        assert_eq!(java_fixed5(1e-7), "0.00000");
        assert_eq!(java_fixed5(-2.5e-6), "-0.00000");
        assert_eq!(java_fixed5(5e-6), "0.00001");
    }

    #[test]
    fn prints_a_backwards_step_as_the_steppers_do() {
        let backwards =
            |dt: f64| failure_message(crate::layout::FAIL_BACKWARDS, [dt, 0.0, 0.0, 0.0], &[]);
        assert_eq!(
            backwards(-1e-4),
            "Stepping backwards in time, timestep=-1.0E-4"
        );
        assert_eq!(
            backwards(-0.05),
            "Stepping backwards in time, timestep=-0.05"
        );
        assert_eq!(backwards(-2.0), "Stepping backwards in time, timestep=-2.0");
    }

    /// No recorded design reaches this one since OpenRocket stopped a rail button at the nose tip giving a NaN drag.
    #[test]
    fn prints_a_nan_acceleration_as_the_steppers_do() {
        assert_eq!(
            failure_message(
                crate::layout::FAIL_NAN_ACCELERATION,
                [f64::NAN, f64::NAN, f64::NAN, f64::NAN],
                &[]
            ),
            "BUG: Simulation resulted in not-a-number (NaN) value for params.a, please report a bug, c=(NaN,NaN,NaN)"
        );
    }
}
