//! The kernel's API (PORT.md, "The kernel's API"): a design is a handle, as in the Java engine's
//! facade, and every read, setter and helper takes JSON and answers JSON, so a host only moves text
//! and arrays across.
//!
//! An answer is `{"ok": value}` or `{"error": message}`. JSON has no NaN or infinity: a figure the host receives as
//! a number of any kind (a motor timeline's infinite ejection, a table row) is written `{"$num": "NaN" | "Infinity" |
//! "-Infinity" | "-0"}`, as the goldens' capture writes it, and a flight's series, the largest data, are raw `f64`
//! columns after the JSON, each written `{"$f64": [start, length, missing]}`: `missing` 1 reads a non-finite value
//! as NaN (the named channels, as the host's backends sanitize them), 0 as null. Arguments come the same way: a number
//! the host passes as NaN or infinity arrives as `$num`.
use crate::bytes::{read_at, write_at};
use crate::front::aero::sweep::AeroSweep;
use crate::front::aero::table::AeroTable;
use crate::front::aero::units::is_length_unit;
use crate::front::attachments::{
    fairing_ends, surface_bump_frontal_area, with_attachment_carriers,
};
use crate::front::design::{
    ComponentInfo, Design, MotorInput, MotorState, MotorTiming, STANDARD_PRESSURE, StaticInfo,
    build_design,
};
use crate::front::expressions::check::{ExpressionSpec, check_expressions};
use crate::front::sim::motor_curve::{motor_similarity, motor_statistics};
use crate::front::sim::result::ShapedFlight;
use crate::layout::{
    EXPRESSION_TYPES, FlightRow, MotorEvalResult, MotorEvalRow, PlacementEvalRow, ReplayPoint,
    TableRow,
};
use serde_json::{Map, Value, json};
use std::cell::RefCell;

/// A design and the aero tables built on it, freed with it.
struct Slot {
    design: Design,
    tables: Vec<AeroTable>,
}

thread_local! {
    /// Every live design, by handle. A freed handle's slot is reused.
    static DESIGNS: RefCell<Vec<Option<Slot>>> = const { RefCell::new(Vec::new()) };
}

/// An answer: its JSON, and the `f64` columns its `$f64` entries point into.
#[derive(Debug, Default)]
pub struct Answer {
    pub json: Value,
    pub floats: Vec<f64>,
}

impl Answer {
    fn ok(value: Value) -> Answer {
        Answer {
            json: value,
            floats: Vec::new(),
        }
    }

    /// The answer as the loader reads it: the JSON's length as a u64, the JSON, zeros to 8 bytes, then the columns.
    pub fn to_bytes(&self) -> Vec<u8> {
        let text = serde_json::to_vec(&self.json).unwrap_or_else(|_| b"null".to_vec());
        let padded = text.len().div_ceil(8) * 8;
        let mut out = Vec::with_capacity(8 + padded + self.floats.len() * 8);
        out.extend_from_slice(&(text.len() as u64).to_le_bytes());
        out.extend_from_slice(&text);
        out.resize(8 + padded, 0);
        for v in &self.floats {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out
    }
}

/// A flight's answer: its series already the columns its JSON names.
impl From<ShapedFlight> for Answer {
    fn from(f: ShapedFlight) -> Answer {
        Answer {
            json: f.json,
            floats: f.columns,
        }
    }
}

/// `{"ok": ...}` or `{"error": ...}` around a call's result.
pub fn envelope(result: Result<Answer, String>) -> Answer {
    match result {
        Ok(mut a) => {
            a.json = json!({ "ok": a.json });
            a
        }
        Err(e) => Answer::ok(json!({ "error": e })),
    }
}

/// A figure the host receives as a number of any kind: a JSON number, or the `$num` form.
pub fn raw(v: f64) -> Value {
    let special = if v.is_nan() {
        "NaN"
    } else if v == f64::INFINITY {
        "Infinity"
    } else if v == f64::NEG_INFINITY {
        "-Infinity"
    } else if v == 0.0 && v.is_sign_negative() {
        "-0"
    } else {
        return json!(v);
    };
    json!({ "$num": special })
}

/// A number from the host: a JSON number or the `$num` form; None for anything else.
pub fn number(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::Object(o) if o.len() == 1 => match o.get("$num").and_then(Value::as_str)? {
            "-0" => Some(-0.0),
            "NaN" => Some(f64::NAN),
            "Infinity" => Some(f64::INFINITY),
            "-Infinity" => Some(f64::NEG_INFINITY),
            _ => None,
        },
        _ => None,
    }
}

/// An argument object as the facade takes it, from JSON: a non-finite number is null, as JSON.stringify writes it.
pub fn decode(v: &Value) -> Value {
    match v {
        Value::Object(o) if o.len() == 1 && o.contains_key("$num") => number(v)
            .and_then(serde_json::Number::from_f64)
            .map_or(Value::Null, Value::Number),
        Value::Object(o) => Value::Object(o.iter().map(|(k, v)| (k.clone(), decode(v))).collect()),
        Value::Array(a) => Value::Array(a.iter().map(decode).collect()),
        other => other.clone(),
    }
}

fn arg(args: &[Value], i: usize) -> &Value {
    args.get(i).unwrap_or(&Value::Null)
}

/// A number argument; `default` when it is left out (null or absent).
fn num_arg(args: &[Value], i: usize, what: &str, default: Option<f64>) -> Result<f64, String> {
    match (arg(args, i), default) {
        (Value::Null, Some(d)) => Ok(d),
        (v, _) => number(v).ok_or_else(|| format!("{what} must be a number")),
    }
}

fn str_arg<'a>(args: &'a [Value], i: usize, what: &str) -> Result<&'a str, String> {
    arg(args, i)
        .as_str()
        .ok_or_else(|| format!("{what} must be a string"))
}

fn bool_arg(args: &[Value], i: usize, what: &str) -> Result<bool, String> {
    arg(args, i)
        .as_bool()
        .ok_or_else(|| format!("{what} must be a boolean"))
}

/// A flight's or batch's `observe` argument as OBSERVE_* flags: null watches nothing, `{"events": bool, "steps":
/// bool}` what it names (front/sim/observe.rs says what the host is told).
fn observe_arg(args: &[Value], i: usize) -> Result<u32, String> {
    use crate::sim::observer::{OBSERVE_EVENTS, OBSERVE_STEPS};
    let v = arg(args, i);
    if v.is_null() {
        return Ok(0);
    }
    let o = v.as_object().ok_or("observe must be an object or null")?;
    let flag = |key: &str, bit: u32| -> Result<u32, String> {
        match o.get(key) {
            None | Some(Value::Null) => Ok(0),
            Some(Value::Bool(b)) => Ok(if *b { bit } else { 0 }),
            Some(_) => Err(format!("observe.{key} must be a boolean")),
        }
    };
    Ok(flag("events", OBSERVE_EVENTS)? | flag("steps", OBSERVE_STEPS)?)
}

/// A flight's or batch's `extend` argument as EXTEND_* flags: null extends nothing, an object of booleans the hooks
/// it names (front/sim/extend.rs says what the host is called with).
fn extend_arg(args: &[Value], i: usize) -> Result<u32, String> {
    use crate::sim::extension::{
        EXTEND_AERO, EXTEND_END, EXTEND_EVENT, EXTEND_MASS, EXTEND_POST_STEP, EXTEND_PRE_STEP,
        EXTEND_START, EXTEND_THRUST, EXTEND_WIND,
    };
    let v = arg(args, i);
    if v.is_null() {
        return Ok(0);
    }
    let o = v.as_object().ok_or("extend must be an object or null")?;
    let hooks = [
        ("start", EXTEND_START),
        ("end", EXTEND_END),
        ("preStep", EXTEND_PRE_STEP),
        ("postStep", EXTEND_POST_STEP),
        ("event", EXTEND_EVENT),
        ("wind", EXTEND_WIND),
        ("thrust", EXTEND_THRUST),
        ("mass", EXTEND_MASS),
        ("aero", EXTEND_AERO),
    ];
    let mut flags = 0;
    for (key, value) in o {
        let bit = hooks
            .iter()
            .find(|(k, _)| k == key)
            .map(|&(_, b)| b)
            .ok_or_else(|| format!("extend has no hook {key}"))?;
        match value {
            Value::Null | Value::Bool(false) => {}
            Value::Bool(true) => flags |= bit,
            _ => return Err(format!("extend.{key} must be a boolean")),
        }
    }
    Ok(flags)
}

fn opt(v: Option<f64>) -> Value {
    v.map_or(Value::Null, |v| json!(v))
}

/// A figure written as the facade writes it: null when it is not finite.
fn figure(v: f64) -> Value {
    if v.is_finite() { json!(v) } else { Value::Null }
}

/// The contract's MotorSpec as the front end reads it.
pub fn motor_input(v: &Value) -> MotorInput {
    let n = |k: &str| v.get(k).and_then(number).unwrap_or(f64::NAN);
    let ns = |k: &str| {
        v.get(k)
            .and_then(Value::as_array)
            .map_or_else(Vec::new, |a| {
                a.iter().map(|x| number(x).unwrap_or(f64::NAN)).collect()
            })
    };
    MotorInput {
        designation: v["designation"].as_str().unwrap_or_default().to_string(),
        diameter: n("diameter"),
        length: n("length"),
        times: ns("times"),
        thrusts: ns("thrusts"),
        masses: ns("masses"),
        cg_x: n("cgX"),
        ejection_delay: n("ejectionDelay"),
        nozzle_exit_diameter: v
            .get("nozzleExitDiameter")
            .filter(|x| !x.is_null())
            .map(|x| number(x).unwrap_or(f64::NAN)),
        published_nozzle_exit: v
            .get("publishedNozzleExit")
            .filter(|x| !x.is_null())
            .map(|x| number(x).unwrap_or(f64::NAN)),
        published_nozzle_throat: v
            .get("publishedNozzleThroat")
            .filter(|x| !x.is_null())
            .map(|x| number(x).unwrap_or(f64::NAN)),
    }
}

fn component_info_json(c: &ComponentInfo) -> Value {
    let mut m = Map::new();
    m.insert("length".into(), opt(c.length));
    m.insert("mass".into(), opt(c.mass));
    m.insert("sectionMass".into(), opt(c.section_mass));
    m.insert("cgX".into(), opt(c.cg_x));
    m.insert("positionX".into(), opt(c.position_x));
    for (key, v) in [
        ("cordLength", c.cord_length),
        ("lineLength", c.line_length),
        ("cd", c.cd),
    ] {
        if let Some(v) = v {
            m.insert(key.into(), opt(v));
        }
    }
    Value::Object(m)
}

fn static_info_json(s: &StaticInfo) -> Value {
    json!({
        "length": opt(s.length),
        "lengthAerodynamic": opt(s.length_aerodynamic),
        "stabilityPercent": opt(s.stability_percent),
        "mass": opt(s.mass),
        "massEmpty": opt(s.mass_empty),
        "cgEmpty": opt(s.cg_empty),
        "cg": opt(s.cg),
        "cp": opt(s.cp),
        "cna": opt(s.cna),
        "stabilityCalibers": opt(s.stability_calibers),
        "refDiameter": opt(s.ref_diameter),
        "rollInertia": opt(s.roll_inertia),
        "pitchInertia": opt(s.pitch_inertia),
        "warnings": s.warnings,
        "warningTexts": s.warning_texts,
    })
}

fn cells(v: &[Option<f64>]) -> Value {
    Value::Array(v.iter().map(|&c| opt(c)).collect())
}

fn sweep_json(s: &AeroSweep) -> Value {
    let drag = |d: &crate::front::aero::sweep::DragSeries| {
        json!({
            "total": cells(&d.total),
            "friction": cells(&d.friction),
            "pressure": cells(&d.pressure),
            "base": cells(&d.base),
        })
    };
    let components: Vec<Value> = s
        .components
        .iter()
        .map(|c| {
            json!({
                "key": c.key,
                "name": c.name,
                "cd": cells(&c.cd),
                "cdInstance": cells(&c.cd_instance),
                "instances": c.instances,
                "type": c.type_name,
                "friction": cells(&c.friction),
                "pressure": cells(&c.pressure),
                "base": cells(&c.base),
                "rollForce": cells(&c.roll_force),
                "rollDamp": cells(&c.roll_damp),
                "cna": cells(&c.cna),
                "cp": cells(&c.cp),
            })
        })
        .collect();
    json!({
        "machs": cells(&s.machs),
        "hasNozzle": s.has_nozzle,
        "nonFinite": s.non_finite,
        "cp": cells(&s.cp),
        "cna": cells(&s.cna),
        "powerOff": drag(&s.power_off),
        "powerOn": drag(&s.power_on),
        "components": components,
    })
}

fn table_row_json(r: &TableRow) -> Value {
    json!({
        "cp": raw(r.cp),
        "cna": raw(r.cna),
        "cn": raw(r.cn),
        "cdOff": raw(r.cd_off),
        "cdOn": raw(r.cd_on),
    })
}

fn timing_json(t: &MotorTiming) -> Value {
    json!({
        "mountId": t.who.mount_id,
        "designation": t.who.designation,
        "ignition": raw(t.timeline.ignition),
        "burnout": raw(t.timeline.burnout),
        "ejection": raw(t.timeline.ejection),
    })
}

fn totals_json(r: &MotorEvalResult) -> Value {
    json!({
        "status": r.status,
        "motorCount": r.motor_count,
        "placementCount": r.placement_count,
        "reserved": r.reserved,
        "thrust": raw(r.thrust),
        "nozzleArea": raw(r.nozzle_area),
        "thrustCorrection": raw(r.thrust_correction),
        "thrustForce": raw(r.thrust_force),
        "motorX": raw(r.motor_x),
        "motorY": raw(r.motor_y),
        "motorZ": raw(r.motor_z),
        "motorMass": raw(r.motor_mass),
        "motorIxx": raw(r.motor_ixx),
        "motorIyy": raw(r.motor_iyy),
        "x": raw(r.x),
        "y": raw(r.y),
        "z": raw(r.z),
        "mass": raw(r.mass),
        "ixx": raw(r.ixx),
        "iyy": raw(r.iyy),
        "jetDamping": raw(r.jet_damping),
    })
}

fn motor_row_json(mount_id: &str, designation: &str, r: &MotorEvalRow) -> Value {
    json!({
        "mountId": mount_id,
        "designation": designation,
        "state": r.state,
        "active": r.active,
        "motorTime": raw(r.motor_time),
        "thrust": raw(r.thrust),
        "eachMass": raw(r.each_mass),
        "eachCmX": raw(r.each_cm_x),
    })
}

fn placement_json(r: &PlacementEvalRow, motor: usize) -> Value {
    json!({
        "x": raw(r.x),
        "y": raw(r.y),
        "z": raw(r.z),
        "mass": raw(r.mass),
        "motor": motor,
    })
}

fn motor_state_json(s: &MotorState) -> Value {
    json!({
        "totals": totals_json(&s.totals),
        "motors": s.motors.iter().map(|m| motor_row_json(&m.who.mount_id, &m.who.designation, &m.row)).collect::<Vec<_>>(),
        "placements": s.placements.iter().map(|p| placement_json(&p.row, p.motor)).collect::<Vec<_>>(),
    })
}

/// A byte buffer the host passes as an array of numbers.
fn bytes_arg(args: &[Value], i: usize) -> Result<Vec<u8>, String> {
    arg(args, i)
        .as_array()
        .and_then(|a| {
            a.iter()
                .map(|b| b.as_u64().and_then(|b| u8::try_from(b).ok()))
                .collect()
        })
        .ok_or_else(|| format!("argument {i} must be bytes"))
}

/// The FlightRow column (its index among the row's f64s) each built-in type reads; None for a type that reads none.
fn builtin_columns() -> Vec<Option<usize>> {
    let n = size_of::<FlightRow>() / size_of::<f64>();
    let mut bytes = vec![0u8; size_of::<FlightRow>()];
    for j in 0..n {
        write_at(&mut bytes, j * size_of::<f64>(), j as f64);
    }
    let probe: FlightRow = read_at(&bytes, 0).expect("a FlightRow of f64s");
    EXPRESSION_TYPES
        .iter()
        .map(|(_, get, _)| {
            let v = get(&probe);
            v.is_finite().then_some(v as usize)
        })
        .collect()
}

/// A recorded branch replayed through the expressions a flight's options calculate (sim::expressions::replay), for
/// comparing the kernel's evaluator with OpenRocket's on OpenRocket's own data. Each point is `{values, posted,
/// timeStep, stored}`: the built-in types' values in EXPRESSION_SYMBOLS order, whether the listener ran there, the time
/// step then, and the STORED_* parts the branch had stored by it. The answer is whether the listener ran at all, and
/// each expression's values, a value per point.
fn replay_expressions(d: &mut Design, options: &Value, points: &Value) -> Result<Value, String> {
    let buffers = d.flight_buffers(options)?;
    let settings = crate::sim::flight::Settings::read(&buffers.options)
        .map_err(|status| format!("astra kernel refused the options (status {status})"))?;
    let program = settings
        .expressions
        .ok_or("the options calculate no expressions")?;
    let count = program.count();
    let columns = builtin_columns();
    let points = points.as_array().map_or(&[][..], Vec::as_slice);
    let mut rows = Vec::with_capacity(points.len());
    let mut marks = Vec::with_capacity(points.len());
    for p in points {
        let mut bytes = vec![0u8; size_of::<FlightRow>()];
        for j in 0..size_of::<FlightRow>() / size_of::<f64>() {
            write_at(&mut bytes, j * size_of::<f64>(), f64::NAN);
        }
        let values = p["values"].as_array().map_or(&[][..], Vec::as_slice);
        for (k, column) in columns.iter().enumerate() {
            if let (Some(j), Some(v)) = (column, values.get(k)) {
                write_at(
                    &mut bytes,
                    j * size_of::<f64>(),
                    number(v).unwrap_or(f64::NAN),
                );
            }
        }
        rows.push(read_at::<FlightRow>(&bytes, 0).expect("a FlightRow"));
        marks.push(ReplayPoint {
            stored: p["stored"].as_u64().unwrap_or(0) as u32,
            posted: u32::from(p["posted"].as_bool().unwrap_or(false)),
            time_step: number(&p["timeStep"]).unwrap_or(f64::NAN),
        });
    }
    let (values, ran) = crate::sim::expressions::replay(
        program,
        settings.time_step,
        settings.random_seed,
        &rows,
        &marks,
    );
    let expressions: Vec<Value> = (0..count)
        .map(|k| {
            Value::Array(
                (0..rows.len())
                    .map(|i| raw(values[i * count + k]))
                    .collect(),
            )
        })
        .collect();
    Ok(json!({ "ran": ran, "expressions": expressions }))
}

/// Builds a design from the host's tree, in a length unit: its handle.
pub fn design_new(tree: &Value, length_unit: &str) -> Result<u32, String> {
    let mut design = build_design(tree)?;
    design.set_length_unit(length_unit);
    let slot = Slot {
        design,
        tables: Vec::new(),
    };
    Ok(DESIGNS.with_borrow_mut(|designs| {
        if let Some(i) = designs.iter().position(Option::is_none) {
            designs[i] = Some(slot);
            i as u32
        } else {
            designs.push(Some(slot));
            (designs.len() - 1) as u32
        }
    }))
}

/// Frees a design and its tables; false for a handle that holds none.
pub fn design_free(handle: u32) -> bool {
    DESIGNS.with_borrow_mut(|designs| {
        designs
            .get_mut(handle as usize)
            .and_then(Option::take)
            .is_some()
    })
}

/// How many designs are live: a test's leak check.
pub fn design_count() -> usize {
    DESIGNS.with_borrow(|designs| designs.iter().flatten().count())
}

/// One read or setter on a design, by the name `AstraDesign` gives it.
pub fn design_call(handle: u32, method: &str, args: &[Value]) -> Result<Answer, String> {
    DESIGNS.with_borrow_mut(|designs| {
        let slot = designs
            .get_mut(handle as usize)
            .and_then(Option::as_mut)
            .ok_or_else(|| format!("astra has no design {handle}"))?;
        call_on(slot, method, args)
    })
}

fn call_on(slot: &mut Slot, method: &str, args: &[Value]) -> Result<Answer, String> {
    let d = &mut slot.design;
    match method {
        "setMotorById" => {
            let motor = motor_input(&decode(arg(args, 1)));
            d.set_motor_by_id(str_arg(args, 0, "componentId")?, &motor)?;
        }
        "setMotorIgnitionById" => {
            let delay = num_arg(args, 2, "delayS", Some(0.0))?;
            let (id, event) = (str_arg(args, 0, "componentId")?, str_arg(args, 1, "event")?);
            d.set_motor_ignition_by_id(id, event, delay)?;
        }
        "setStageActiveById" => {
            let active = bool_arg(args, 1, "active")?;
            d.set_stage_active_by_id(str_arg(args, 0, "componentId")?, active)?;
        }
        "setAeroModel" => d.set_aero_model(str_arg(args, 0, "model")?)?,
        "setRogersKbf" => d.set_rogers_kbf(bool_arg(args, 0, "enabled")?),
        "setSupersonicAero" => d.set_supersonic_aero(bool_arg(args, 0, "enabled")?),
        "setStubbyNoseFloor" => d.set_stubby_nose_floor(bool_arg(args, 0, "enabled")?),
        "setLengthUnit" => d.set_length_unit(str_arg(args, 0, "symbol")?),
        "flight" => {
            let observe = observe_arg(args, 1)?;
            let extend = extend_arg(args, 2)?;
            return d
                .flight_with(&decode(arg(args, 0)), observe, extend)
                .map(Answer::from);
        }
        _ => return read(slot, method, args).map(Answer::ok),
    }
    Ok(Answer::ok(Value::Null))
}

/// A read on a design that answers JSON alone.
fn read(slot: &mut Slot, method: &str, args: &[Value]) -> Result<Value, String> {
    let d = &mut slot.design;
    Ok(match method {
        "componentMasses" => d
            .component_masses()
            .iter()
            .map(|r| {
                json!({
                    "key": r.key,
                    "name": r.name,
                    "eachMass": figure(r.each_mass),
                    "mass": figure(r.mass),
                    "cg": figure(r.cg),
                })
            })
            .collect(),
        "componentInfo" => {
            component_info_json(&d.component_info(str_arg(args, 0, "componentId")?)?)
        }
        "staticInfo" => static_info_json(&d.static_info()?),
        "aeroSweep" => sweep_json(&d.aero_sweep(&decode(arg(args, 0)))?),
        "aeroTable" => {
            let max_mach = num_arg(args, 0, "maxMach", None)?;
            let max_aoa = num_arg(args, 1, "maxAoaDeg", None)?;
            let table = d.aero_table(max_mach, max_aoa)?;
            slot.tables.push(table);
            json!(slot.tables.len() - 1)
        }
        "tableLookup" | "tableDirect" => {
            let i = arg(args, 0).as_u64().unwrap_or(u64::MAX) as usize;
            let table = slot
                .tables
                .get(i)
                .ok_or_else(|| format!("astra has no aero table {i}"))?;
            let mach = num_arg(args, 1, "mach", None)?;
            let aoa = num_arg(args, 2, "aoaRad", None)?;
            let row = if method == "tableLookup" {
                table.lookup(mach, aoa)?
            } else {
                table.direct(mach, aoa)?
            };
            table_row_json(&row)
        }
        "worstThetaDeg" => {
            let mach = num_arg(args, 0, "mach", Some(0.3))?;
            let aoa = num_arg(args, 1, "aoaDeg", Some(0.0))?;
            raw(d.worst_theta_deg(mach, aoa)?)
        }
        "dryMass" => {
            let grounded = arg(args, 0)
                .as_array()
                .ok_or("groundedStageIds must be an array")?
                .iter()
                .map(|v| v.as_str().ok_or("groundedStageIds must hold strings"))
                .collect::<Result<Vec<_>, _>>()?;
            figure(d.dry_mass(&grounded)?)
        }
        "stageFigures" => d
            .stage_figures()
            .iter()
            .map(|f| json!({ "mass": opt(f.mass), "stackCg": opt(f.stack_cg) }))
            .collect(),
        "aeroForces" => {
            let mach = num_arg(args, 0, "mach", None)?;
            let aoa = num_arg(args, 1, "aoaRad", None)?;
            let theta = num_arg(args, 2, "thetaRad", None)?;
            let f = d.aero_forces(mach, aoa, theta)?;
            json!({ "cp": raw(f.cp), "cna": raw(f.cna), "cn": raw(f.cn) })
        }
        "motorTimeline" => d.motor_timeline()?.iter().map(timing_json).collect(),
        "motorState" => {
            let time = num_arg(args, 0, "timeS", None)?;
            let pressure = num_arg(args, 1, "pressurePa", Some(STANDARD_PRESSURE))?;
            motor_state_json(&d.motor_state(time, pressure)?)
        }
        "batch" => {
            let observe = observe_arg(args, 1)?;
            let extend = extend_arg(args, 2)?;
            Value::Array(d.batch_with(&decode(arg(args, 0)), observe, extend)?)
        }
        "flightBuffers" => {
            let b = d.flight_buffers(&decode(arg(args, 0)))?;
            json!({ "model": b.model, "options": b.options, "probe": b.probe })
        }
        "batchBuffers" => {
            let (models, samples) = d.batch_buffers(&decode(arg(args, 0)))?;
            json!({ "models": models, "samples": samples })
        }
        "replayExpressions" => replay_expressions(d, &decode(arg(args, 0)), arg(args, 1))?,
        other => return Err(format!("astra has no design read {other}")),
    })
}

/// One helper the host calls without a design.
pub fn helper(method: &str, args: &[Value]) -> Result<Answer, String> {
    let curve = |v: &Value| -> (Vec<f64>, Vec<f64>) {
        let points = v.as_array().map_or(&[][..], Vec::as_slice);
        let at = |p: &Value, i: usize| p.get(i).and_then(number).unwrap_or(f64::NAN);
        (
            points.iter().map(|p| at(p, 0)).collect(),
            points.iter().map(|p| at(p, 1)).collect(),
        )
    };
    let value = match method {
        "checkExpressions" => {
            let specs: Vec<ExpressionSpec> = arg(args, 0)
                .as_array()
                .map_or(&[][..], Vec::as_slice)
                .iter()
                .map(|e| ExpressionSpec {
                    symbol: e["symbol"].as_str().unwrap_or("").to_string(),
                    expression: e["expression"].as_str().unwrap_or("").to_string(),
                })
                .collect();
            let faults: Vec<Value> = check_expressions(&specs)
                .iter()
                .map(|f| {
                    json!({
                        "symbol": f.symbol.map(|c| c.code()),
                        "expression": f.expression.map(|c| c.code()),
                    })
                })
                .collect();
            Value::Array(faults)
        }
        "motorStatistics" => {
            let (t, f) = curve(arg(args, 0));
            let s = motor_statistics(&t, &f)?;
            json!({
                "burnTime": opt(s.burn_time),
                "averageThrust": opt(s.average_thrust),
                "maxThrust": opt(s.max_thrust),
                "totalImpulse": opt(s.total_impulse),
            })
        }
        "motorSimilarity" => {
            let (t1, f1) = curve(arg(args, 0));
            let (t2, f2) = curve(arg(args, 1));
            raw(motor_similarity(&t1, &f1, &t2, &f2)?)
        }
        "fairingEnds" => {
            let empty = Map::new();
            let (fore, aft) = fairing_ends(arg(args, 0).as_object().unwrap_or(&empty));
            json!({ "fore": fore, "aft": aft })
        }
        "isLengthUnit" => json!(is_length_unit(str_arg(args, 0, "symbol")?)),
        "attachmentCarriers" => with_attachment_carriers(&decode(arg(args, 0))),
        "surfaceBumpFrontalArea" => raw(surface_bump_frontal_area(
            num_arg(args, 0, "radius", None)?,
            num_arg(args, 1, "width", None)?,
            num_arg(args, 2, "height", None)?,
        )),
        "version" => json!(crate::VERSION),
        "expressionSymbols" => json!(&crate::layout::EXPRESSION_SYMBOLS[..]),
        "seriesKeys" => json!(crate::front::sim::result::series_keys().collect::<Vec<_>>()),
        "storedBits" => {
            use crate::layout::{
                STORED_ACCELERATION, STORED_CONDITIONS, STORED_CORIOLIS, STORED_DATA,
                STORED_FORCES, STORED_MASS, STORED_MOTOR_MASS, STORED_PAST_GUIDE, STORED_STABILITY,
            };
            json!({
                "DATA": STORED_DATA,
                "CORIOLIS": STORED_CORIOLIS,
                "ACCELERATION": STORED_ACCELERATION,
                "MASS": STORED_MASS,
                "MOTOR_MASS": STORED_MOTOR_MASS,
                "CONDITIONS": STORED_CONDITIONS,
                "FORCES": STORED_FORCES,
                "PAST_GUIDE": STORED_PAST_GUIDE,
                "STABILITY": STORED_STABILITY,
            })
        }
        "flightGoldenLine" => {
            let (model, options) = (bytes_arg(args, 1)?, bytes_arg(args, 2)?);
            json!(crate::golden::flight_line(
                str_arg(args, 0, "name")?,
                &crate::flight(&model, &options)
            )?)
        }
        "batchGoldenLine" => {
            let (count, answer) =
                crate::golden::fly_batch(&bytes_arg(args, 1)?, &bytes_arg(args, 2)?)?;
            json!(crate::golden::batch_line(
                str_arg(args, 0, "name")?,
                count,
                &answer
            ))
        }
        "aeroTableGrid" => {
            use crate::front::aero::table::{
                TABLE_AOA_STEP_DEG, TABLE_MACH_STEP, aoa_grid, mach_grid,
            };
            let max_mach = num_arg(args, 0, "maxMach", None)?;
            let max_aoa = num_arg(args, 1, "maxAoaDeg", None)?;
            let raws = |v: Vec<f64>| Value::Array(v.into_iter().map(raw).collect());
            json!({
                "machs": raws(mach_grid(max_mach, TABLE_MACH_STEP)),
                "aoasRad": raws(aoa_grid(max_aoa, TABLE_AOA_STEP_DEG)),
            })
        }
        other => return Err(format!("astra has no helper {other}")),
    };
    Ok(Answer::ok(value))
}

/// A request's JSON: `{"method": name, "args": [...]}`.
fn request(bytes: &[u8]) -> Result<(String, Vec<Value>), String> {
    let v: Value = serde_json::from_slice(bytes)
        .map_err(|e| format!("astra could not read the request: {e}"))?;
    let method = v["method"]
        .as_str()
        .ok_or("astra could not read the request: no method")?
        .to_string();
    let args = v["args"].as_array().cloned().unwrap_or_default();
    Ok((method, args))
}

/// `astra_design_new`'s request, `{"tree": ..., "lengthUnit": ...}`: the handle.
pub fn design_new_bytes(bytes: &[u8]) -> Answer {
    envelope((|| {
        let v: Value = serde_json::from_slice(bytes)
            .map_err(|e| format!("astra could not read the design: {e}"))?;
        let unit = v["lengthUnit"].as_str().unwrap_or("cm");
        design_new(&v["tree"], unit).map(|h| Answer::ok(json!(h)))
    })())
}

pub fn design_call_bytes(handle: u32, bytes: &[u8]) -> Answer {
    envelope(request(bytes).and_then(|(method, args)| design_call(handle, &method, &args)))
}

pub fn helper_bytes(bytes: &[u8]) -> Answer {
    envelope(request(bytes).and_then(|(method, args)| helper(&method, &args)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tree() -> Value {
        json!({ "components": [{ "type": "stage", "id": "s", "children": [
            { "type": "nosecone", "id": "n", "length": 0.1, "aftRadius": 0.02 },
            { "type": "bodytube", "id": "t", "length": 0.3, "outerRadius": 0.02 }
        ]}]})
    }

    #[test]
    fn a_handle_is_reused_once_freed() {
        let a = design_new(&tree(), "cm").unwrap();
        let b = design_new(&tree(), "cm").unwrap();
        assert_ne!(a, b);
        assert!(design_free(a));
        assert!(!design_free(a));
        assert_eq!(design_new(&tree(), "cm").unwrap(), a);
        design_free(a);
        design_free(b);
        assert!(design_call(a, "staticInfo", &[]).is_err());
    }

    #[test]
    fn numbers_cross_in_both_forms() {
        for v in [1.5, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -0.0] {
            let back = number(&raw(v)).unwrap();
            assert!(back.to_bits() == v.to_bits() || (v.is_nan() && back.is_nan()));
        }
        assert_eq!(decode(&json!({"a": {"$num": "NaN"}})), json!({"a": null}));
    }

    #[test]
    fn an_answer_carries_its_columns_after_the_json() {
        let a = Answer {
            json: json!({"x": 1}),
            floats: vec![2.5, f64::NAN],
        };
        let bytes = a.to_bytes();
        let len = u64::from_le_bytes(bytes[..8].try_into().unwrap()) as usize;
        assert_eq!(&bytes[8..8 + len], br#"{"x":1}"#);
        assert_eq!(bytes.len(), 8 + 8 + 16);
        assert_eq!(f64::from_le_bytes(bytes[16..24].try_into().unwrap()), 2.5);
    }

    #[test]
    fn a_flight_answers_its_series_as_columns() {
        let h = design_new(&tree(), "cm").unwrap();
        let a = design_call(h, "flight", &[json!({})]).unwrap();
        let time = &a.json["series"]["time"]["$f64"];
        assert_eq!(time[2], json!(1));
        assert!(a.floats.len() >= time[1].as_u64().unwrap() as usize);
        design_free(h);
    }

    #[test]
    fn each_built_in_type_reads_its_own_column() {
        let columns = builtin_columns();
        let mut values: Vec<Value> = (0..columns.len()).map(|k| json!(k as f64 + 0.5)).collect();
        values[0] = json!(1.0);
        let mut bytes = vec![0u8; size_of::<FlightRow>()];
        for (k, c) in columns.iter().enumerate() {
            if let Some(j) = c {
                write_at(&mut bytes, j * 8, number(&values[k]).unwrap());
            }
        }
        let row: FlightRow = read_at(&bytes, 0).unwrap();
        for (k, (symbol, get, _)) in EXPRESSION_TYPES.iter().enumerate() {
            match columns[k] {
                Some(_) => assert_eq!(get(&row), number(&values[k]).unwrap(), "{symbol}"),
                None => assert!(get(&row).is_nan(), "{symbol}"),
            }
        }
    }

    /// One phase's milliseconds: the median over runs.
    fn median_ms(mut xs: Vec<f64>) -> f64 {
        xs.sort_by(f64::total_cmp);
        xs[xs.len() / 2]
    }

    /// Where a flight's time goes inside the kernel, from the request's bytes to the answer's: each phase timed apart,
    /// natively, on the same design and request the host's bench sent.
    fn flight_phases(handle: u32, request_bytes: &[u8], runs: usize) -> Value {
        use std::time::Instant;
        let ms = |t: Instant| t.elapsed().as_secs_f64() * 1000.0;
        let mut phases: [Vec<f64>; 6] = Default::default();
        let mut answer_bytes = 0;
        for run in 0..runs + 3 {
            let t = Instant::now();
            let (_, args) = request(request_bytes).expect("a flight request");
            let options = decode(arg(&args, 0));
            let parse = ms(t);
            let (compile, hot, whole, value) = DESIGNS.with_borrow_mut(|designs| {
                let d = &mut designs[handle as usize].as_mut().expect("a design").design;
                // The flight's own prefix (aero settings, options, the flight model), then its flights alone.
                let t = Instant::now();
                let b = d.flight_buffers(&options).expect("the flight's buffers");
                let compile = ms(t);
                let t = Instant::now();
                std::hint::black_box(crate::flight(&b.model, &b.options));
                if let Some(probe) = &b.probe {
                    std::hint::black_box(crate::flight(&b.model, probe));
                }
                let hot = ms(t);
                let t = Instant::now();
                let value = d.flight(&options).expect("a flight");
                (compile, hot, ms(t), value)
            });
            let t = Instant::now();
            let bytes = envelope(Ok(Answer::from(value))).to_bytes();
            let encode = ms(t);
            answer_bytes = bytes.len();
            if run >= 3 {
                // The whole read, less what its prefix and its flights take: the result shaped as the host's values.
                let shape = (whole - compile - hot).max(0.0);
                for (p, v) in phases.iter_mut().zip([
                    parse,
                    compile,
                    hot,
                    shape,
                    encode,
                    parse + whole + encode,
                ]) {
                    p.push(v);
                }
            }
        }
        let [parse, compile, hot, shape, encode, total] = phases.map(median_ms);
        json!({
            "total": total, "parse": parse, "compile": compile, "hot": hot, "shape": shape, "encode": encode,
            "answerBytes": answer_bytes,
        })
    }

    /// A host's captured boundary requests (ASTRA_BOUNDARY_REQUESTS) replayed
    /// natively, each flight split into its phases, written to ASTRA_BOUNDARY_OUT. Native timings are not the WASM
    /// build's, but the phases' shares are what this reads. Ignored: a timing, run on purpose with --ignored.
    #[test]
    #[ignore = "a timing, run on purpose with --ignored"]
    fn boundary_cost() {
        let (Ok(input), Ok(output)) = (
            std::env::var("ASTRA_BOUNDARY_REQUESTS"),
            std::env::var("ASTRA_BOUNDARY_OUT"),
        ) else {
            return;
        };
        let designs: Value =
            serde_json::from_slice(&std::fs::read(input).expect("the requests")).expect("JSON");
        let mut rows = Vec::new();
        for d in designs.as_array().expect("a list of designs") {
            let mut handle = None;
            for r in d["requests"].as_array().expect("requests") {
                let text = r["text"].as_str().expect("a request").as_bytes();
                if r["kind"] == "new" {
                    let a = design_new_bytes(text);
                    handle = Some(a.json["ok"].as_u64().expect("a handle") as u32);
                    continue;
                }
                let h = handle.expect("a design before its calls");
                let (method, args) = request(text).expect("a request");
                if method == "flight" {
                    let series = decode(arg(&args, 0))["series"]
                        .as_str()
                        .unwrap_or("full")
                        .to_string();
                    rows.push(json!({
                        "id": d["id"], "series": series, "phases": flight_phases(h, text, 20),
                    }));
                } else {
                    design_call(h, &method, &args).expect("a setter");
                }
            }
            if let Some(h) = handle {
                design_free(h);
            }
        }
        std::fs::write(output, serde_json::to_vec(&rows).expect("JSON")).expect("the timings");
    }

    /// A recorded case's design, built and set up as engine-java's goldens record it: its handle.
    fn recorded(name: &str) -> (Value, u32) {
        let path = format!(
            "{}/tests/java/cases/{name}.json",
            env!("CARGO_MANIFEST_DIR")
        );
        let c: Value = serde_json::from_slice(&std::fs::read(path).expect("a case")).expect("JSON");
        let h = design_new(&c["input"]["tree"], "cm").expect("a design");
        for call in c["calls"].as_array().into_iter().flatten() {
            let call = call["call"].as_array().expect("a call");
            let method = call[0].as_str().expect("a method");
            design_call(h, method, &call[1..]).expect("a setup call");
        }
        (c, h)
    }

    /// A flight's answer, every column written out.
    fn flown(h: u32, options: &Value) -> Value {
        DESIGNS.with_borrow_mut(|designs| {
            let d = &mut designs[h as usize].as_mut().expect("a design").design;
            d.flight(options).expect("a flight").expanded()
        })
    }

    /// A flight on the model compiled for the one before answers as a design compiling it afresh, and a change to the
    /// design between two flights (a stage grounded, the length unit) compiles it again.
    #[test]
    fn a_flight_model_is_reused_only_while_nothing_it_comes_from_changed() {
        let name = "ork_public_examples_two-stage-high-power-rocket_ork__0";
        let (c, h) = recorded(name);
        let options = &c["input"]["flights"][0];
        let booster = c["input"]["tree"]["components"][1]["id"].clone();
        let fresh = |calls: &[(&str, Vec<Value>)]| {
            let (_, f) = recorded(name);
            for (method, args) in calls {
                design_call(f, method, args).expect("a setter");
            }
            let answer = flown(f, options);
            design_free(f);
            answer
        };
        let hits = || {
            DESIGNS.with_borrow(|designs| {
                designs[h as usize]
                    .as_ref()
                    .expect("a design")
                    .design
                    .flight_model_hits()
            })
        };

        let first = flown(h, options);
        assert_eq!(hits(), Some(0), "the model is kept");
        assert_eq!(flown(h, options), first);
        assert_eq!(hits(), Some(1), "a second flight reuses it");
        // staticInfo fills a part's cached location: the next flight compiles from the tree as it is now.
        design_call(h, "staticInfo", &[]).expect("a read");
        assert_eq!(flown(h, options), first);
        assert_eq!(hits(), Some(0), "state a read filled compiles once more");
        design_call(h, "staticInfo", &[]).expect("a read");
        assert_eq!(flown(h, options), first);
        assert_eq!(flown(h, options), first);
        assert_eq!(
            hits(),
            Some(2),
            "once filled, a read between flights changes nothing"
        );
        assert_eq!(first, fresh(&[]));

        let ground = ("setStageActiveById", vec![booster.clone(), json!(false)]);
        design_call(h, ground.0, &ground.1).expect("a stage");
        let grounded = flown(h, options);
        assert_eq!(
            hits(),
            Some(0),
            "a grounded booster compiles the model again"
        );
        assert_ne!(grounded, first, "a grounded booster flies another rocket");
        assert_eq!(grounded, fresh(std::slice::from_ref(&ground)));

        let unit = ("setLengthUnit", vec![json!("in")]);
        design_call(h, unit.0, &unit.1).expect("a unit");
        assert_eq!(flown(h, options), fresh(&[ground, unit]));
        design_free(h);
    }

    #[test]
    fn a_refusal_is_its_message() {
        let h = design_new(&tree(), "cm").unwrap();
        let a = design_call_bytes(h, br#"{"method":"componentInfo","args":["nope"]}"#);
        assert_eq!(a.json, json!({"error": "Unknown component id: 'nope'"}));
        let a = helper_bytes(br#"{"method":"isLengthUnit","args":["in"]}"#);
        assert_eq!(a.json, json!({"ok": true}));
        let a = helper_bytes(br#"{"method":"version","args":[]}"#);
        assert_eq!(a.json, json!({"ok": env!("CARGO_PKG_VERSION")}));
        design_free(h);
    }
}
