//! The facade's tree builder (engine-java's ComponentFactory and OpenRocketEngine.buildRocket): the same defaults, the
//! same setter order and the same post-attach passes, because OpenRocket's setters clamp against whatever the part's
//! neighbors say at the moment each one runs. Every refusal is the facade's message.
use super::assemblies::RadiusMethod;
use super::body::Shape;
use super::fins::{CrossSection, Pt};
use super::math::equals;
use super::rings::{cluster_key, cluster_points_of};
use super::text::java_double;
use super::tree::{AxialMethod, Id, Kind, Material, MaterialType, Tree, finish_roughness};
use crate::layout::{CD_BODY_RATIO, CD_BODY_SCALED};
use core::f64::consts::PI;
use serde_json::{Map, Value};
use std::collections::HashMap;

type Node = Map<String, Value>;
type Res<T> = Result<T, String>;

/// ComponentFactory.MAX_MAGNITUDE.
const MAX_MAGNITUDE: f64 = 1e6;
const MAX_INSTANCE_COUNT: f64 = 64.0;
const MAX_FIN_COUNT: f64 = 8.0;
const MAX_LINE_COUNT: f64 = 1024.0;
/// Matches the browser's importLimits.MAX_FIN_POINTS.
const MAX_FIN_POINTS: usize = 10000;
const MAX_COMPONENTS: usize = 1000;
const MAX_TOTAL_INSTANCES: f64 = 20000.0;
const MAX_AUTO_RADIUS_RUN: usize = 16;

const NON_NEGATIVE: &[&str] = &[
    "length",
    "thickness",
    "outerRadius",
    "innerRadius",
    "radius",
    "aftRadius",
    "foreRadius",
    "height",
    "rootChord",
    "tipChord",
    "diameter",
    "outerDiameter",
    "innerDiameter",
    "shoulderLength",
    "shoulderRadius",
    "shoulderThickness",
    "foreShoulderLength",
    "foreShoulderRadius",
    "foreShoulderThickness",
    "aftShoulderLength",
    "aftShoulderRadius",
    "aftShoulderThickness",
    "lineLength",
    "width",
    "cordLength",
    "stripLength",
    "stripWidth",
    "density",
    "surfaceDensity",
    "lineDensity",
    "filletDensity",
    "mass",
    "overrideMass",
    "filletRadius",
    "finLeRadius",
    "tabHeight",
    "tabLength",
    "flangeHeight",
    "baseHeight",
    "screwHeight",
    "instanceSeparation",
    "deployDelay",
    "deployAltitude",
    "cd",
    "ignitionDelay",
];

// ---- JsonLite and ComponentFactory's checked readers ----

/// A value the tree's JSON would carry: absent and null read as absent.
fn raw<'a>(node: &'a Node, key: &str) -> Option<&'a Value> {
    match node.get(key) {
        None | Some(Value::Null) => None,
        Some(Value::Number(n)) if !n.as_f64().is_some_and(f64::is_finite) => None,
        Some(v) => Some(v),
    }
}

/// getClass().getSimpleName() of the value JsonLite parsed.
fn java_class(v: Option<&Value>) -> &'static str {
    match v {
        None | Some(Value::Null) => "null",
        Some(Value::Number(_)) => "Double",
        Some(Value::Bool(_)) => "Boolean",
        Some(Value::String(_)) => "String",
        Some(Value::Array(_)) => "ArrayList",
        Some(Value::Object(_)) => "LinkedHashMap",
    }
}

/// JsonLite.wrongType.
fn wrong_type(key: &str, v: Option<&Value>, want: &str) -> String {
    format!("JSON: key '{key}' should be {want}, got {}", java_class(v))
}

/// JsonLite.dbl: a number or the fallback, unchecked.
fn json_dbl(node: &Node, key: &str, fallback: f64) -> Res<f64> {
    match raw(node, key) {
        None => Ok(fallback),
        Some(Value::Number(n)) => Ok(n.as_f64().unwrap_or(f64::NAN)),
        v => Err(wrong_type(key, v, "a number")),
    }
}

/// ComponentFactory.dbl: JsonLite.dbl within MAX_MAGNITUDE, and not negative for a size.
fn dbl(node: &Node, key: &str, fallback: f64) -> Res<f64> {
    let v = json_dbl(node, key, fallback)?;
    if v.abs() > MAX_MAGNITUDE {
        return Err(format!(
            "'{key}' is out of range (got {}; the limit is {})",
            java_double(v),
            java_double(MAX_MAGNITUDE)
        ));
    }
    if v < 0.0 && NON_NEGATIVE.contains(&key) {
        return Err(format!(
            "'{key}' must not be negative (got {})",
            java_double(v)
        ));
    }
    Ok(v)
}

fn bool_(node: &Node, key: &str, fallback: bool) -> Res<bool> {
    match raw(node, key) {
        None => Ok(fallback),
        Some(Value::Bool(b)) => Ok(*b),
        v => Err(wrong_type(key, v, "a boolean")),
    }
}

fn str_opt(node: &Node, key: &str) -> Res<Option<String>> {
    match raw(node, key) {
        None => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.clone())),
        v => Err(wrong_type(key, v, "a string")),
    }
}

fn str_or(node: &Node, key: &str, fallback: &str) -> Res<String> {
    Ok(str_opt(node, key)?.unwrap_or_else(|| fallback.to_string()))
}

fn count(node: &Node, key: &str, fallback: f64, max: f64, min: f64) -> Res<usize> {
    let v = dbl(node, key, fallback)?;
    if v.is_nan() || v != v.floor() || v < min || v > max {
        return Err(format!(
            "'{key}' must be a whole number in {}..{} (got {})",
            min as i64,
            max as i64,
            java_double(v)
        ));
    }
    Ok(v as usize)
}

fn obj<'a>(node: &'a Node, key: &str) -> Option<&'a Node> {
    node.get(key).and_then(Value::as_object)
}

/// JsonLite.objList of 'children'.
fn children(node: &Node) -> Res<Vec<Node>> {
    match raw(node, "children") {
        None => Ok(Vec::new()),
        Some(Value::Array(list)) => list
            .iter()
            .map(|o| match o {
                Value::Object(m) => Ok(m.clone()),
                other => Err(format!(
                    "JSON: every entry of 'children' should be an object, got {}",
                    java_class(Some(other))
                )),
            })
            .collect(),
        v => Err(wrong_type("children", v, "a list")),
    }
}

fn with_children(list: Option<&Value>) -> Node {
    let mut m = Map::new();
    if let Some(v) = list {
        m.insert("children".into(), v.clone());
    }
    m
}

// ---- ComponentFactory.checkSize ----

struct SizeTotals {
    parts: usize,
    instances: f64,
    run: usize,
}

/// ComponentFactory.checkSize: refuses a tree too large to build in reasonable time, before any part is built.
fn check_size(root: &Node) -> Res<()> {
    size_of(
        root,
        1.0,
        &mut SizeTotals {
            parts: 0,
            instances: 0.0,
            run: 0,
        },
    )
}

fn size_of(node: &Node, copies: f64, totals: &mut SizeTotals) -> Res<()> {
    for kid in children(node)? {
        totals.parts += 1;
        if totals.parts > MAX_COMPONENTS {
            return Err(format!("The design has more than {MAX_COMPONENTS} parts"));
        }
        let here = copies * instances_of(&kid)?;
        totals.instances += here;
        if totals.instances > MAX_TOTAL_INSTANCES {
            return Err(format!(
                "The design has more than {} parts once pod, cluster, fin and instance counts are multiplied out",
                MAX_TOTAL_INSTANCES as i64
            ));
        }
        if let Some(auto) = auto_radius_of(&kid)? {
            totals.run = if auto { totals.run + 1 } else { 0 };
        }
        if totals.run > MAX_AUTO_RADIUS_RUN {
            return Err(format!(
                "The design has more than {MAX_AUTO_RADIUS_RUN} automatic-radius parts in a row"
            ));
        }
        // A pod's run continues the main line's count, and nothing inside it resets that count.
        let main_run = totals.run;
        size_of(&kid, here, totals)?;
        if is_assembly(&kid)? {
            totals.run = main_run;
        }
    }
    Ok(())
}

fn is_assembly(node: &Node) -> Res<bool> {
    let t = str_or(node, "type", "")?;
    Ok(t == "podset" || t == "parallelstage")
}

/// None for a part with no radius of its own to size; the flags `create` reads.
fn auto_radius_of(node: &Node) -> Res<Option<bool>> {
    Ok(match str_or(node, "type", "")?.as_str() {
        "nosecone" => Some(bool_(node, "aftRadiusAuto", false)?),
        "bodytube" => Some(bool_(node, "outerRadiusAuto", false)?),
        "transition" => Some(
            bool_(node, "foreRadiusAuto", false)?
                || bool_(node, "aftRadiusAuto", false)?
                || json_dbl(node, "foreRadius", f64::NAN)?.is_nan()
                || json_dbl(node, "aftRadius", f64::NAN)?.is_nan(),
        ),
        _ => None,
    })
}

/// How many copies the kernel places of this node, and so of everything inside it.
fn instances_of(node: &Node) -> Res<f64> {
    Ok(match str_or(node, "type", "")?.as_str() {
        "podset" | "parallelstage" => {
            count(node, "instanceCount", 2.0, MAX_INSTANCE_COUNT, 1.0)? as f64
        }
        "launchlug" | "railbutton" | "centeringring" | "bulkhead" | "engineblock" => {
            count(node, "instanceCount", 1.0, MAX_INSTANCE_COUNT, 1.0)? as f64
        }
        "trapezoidfinset" | "ellipticalfinset" | "freeformfinset" => {
            count(node, "finCount", 3.0, MAX_FIN_COUNT, 1.0)? as f64
        }
        "tubefinset" => count(node, "finCount", 6.0, MAX_FIN_COUNT, 1.0)? as f64,
        "innertube" => {
            // An unknown name is refused when the tube is built.
            match str_opt(node, "cluster")?
                .as_deref()
                .and_then(cluster_points_of)
            {
                Some(points) => (points.len() / 2) as f64,
                None => 1.0,
            }
        }
        _ => 1.0,
    })
}

/// ComponentFactory.enumKey: desktop writes `lower_stage_separation`.
fn enum_key(name: &str) -> String {
    name.to_lowercase().replace('_', "")
}

/// ComponentFactory's refusal of an unknown enum name, with the names it lists.
fn unknown_name(what: &str, name: &str, expected: &str) -> String {
    format!("Unknown {what}: '{name}' (expected one of {expected})")
}

fn shape_of(name: &str) -> Res<Shape> {
    Shape::from_key(&enum_key(name)).ok_or_else(|| {
        unknown_name(
            "nose or transition shape",
            name,
            "conical, ogive, ellipsoid, power, parabolic, haack",
        )
    })
}

pub fn axial_method_of(name: &str) -> Res<AxialMethod> {
    Ok(match enum_key(name).as_str() {
        "top" => AxialMethod::Top,
        "middle" => AxialMethod::Middle,
        "bottom" => AxialMethod::Bottom,
        "absolute" => AxialMethod::Absolute,
        "after" => AxialMethod::After,
        _ => {
            return Err(unknown_name(
                "position method",
                name,
                "top, middle, bottom, absolute, after",
            ));
        }
    })
}

fn cross_section_of(name: &str) -> Res<CrossSection> {
    Ok(match enum_key(name).as_str() {
        "square" => CrossSection::Square,
        "rounded" => CrossSection::Rounded,
        "airfoil" => CrossSection::Airfoil,
        _ => {
            return Err(unknown_name(
                "fin cross-section",
                name,
                "square, rounded, airfoil",
            ));
        }
    })
}

/// OpenRocketEngine.ignitionEventOf.
pub fn ignition_event_of(name: &str) -> Res<String> {
    let k = enum_key(name);
    if !["automatic", "launch", "ejectioncharge", "burnout", "never"].contains(&k.as_str()) {
        return Err(format!("Unknown ignition event: {name}"));
    }
    Ok(k)
}

const MASS_COMPONENT_TYPES: &[&str] = &[
    "masscomponent",
    "altimeter",
    "flightcomputer",
    "deploymentcharge",
    "tracker",
    "payload",
    "recoveryhardware",
    "battery",
];
const DEPLOY_EVENTS: &[&str] = &[
    "launch",
    "ejection",
    "apogee",
    "altitude",
    "lowerstageseparation",
    "never",
];
/// m: the roughest surface a part may state, the roughest finish's.
const MAX_ROUGHNESS: f64 = 500.0e-6;
const FINISHES: &[&str] = &[
    "rough",
    "roughunfinished",
    "unfinished",
    "normal",
    "regular",
    "smooth",
    "polished",
    "finishpolished",
    "optimum",
    "mirror",
];
const AIRFOILS: &[&str] = &[
    "hexagonal",
    "naca",
    "doublewedge",
    "biconvex",
    "hexbluntbase",
    "singlewedge",
];
const SEPARATION_EVENTS: &[&str] = &[
    "launch",
    "ignition",
    "burnout",
    "ejection",
    "upperignition",
    "altitudeascending",
    "apogee",
    "altitudedescending",
    "never",
];

fn check_enum(value: Option<&str>, known: &[&str], what: &str, expected: &str) -> Res<()> {
    if let Some(v) = value
        && !known.contains(&enum_key(v).as_str())
    {
        return Err(unknown_name(what, v, expected));
    }
    Ok(())
}

/// ComponentFactory.applyDeployment: the default deployment configuration, deployAltitude in m above the site.
fn apply_deployment(t: &mut Tree, device: Id, node: &Node) -> Res<()> {
    let event = str_opt(node, "deployEvent")?;
    check_enum(
        event.as_deref(),
        DEPLOY_EVENTS,
        "deploy event",
        "launch, ejection, apogee, altitude, lower_stage_separation, never",
    )?;
    if let Some(e) = event {
        t.recovery_mut(device).deploy_event = enum_key(&e);
    }
    let altitude = dbl(node, "deployAltitude", f64::NAN)?;
    if !altitude.is_nan() {
        t.set_deploy_altitude(device, altitude);
    }
    let delay = dbl(node, "deployDelay", f64::NAN)?;
    if !delay.is_nan() {
        t.set_deploy_delay(device, delay);
    }
    Ok(())
}

/// Checks only: the default ignition changes no flight, and none of it reaches mass.
fn default_ignition(node: &Node) -> Res<()> {
    if let Some(e) = str_opt(node, "ignitionEvent")? {
        ignition_event_of(&e)?;
    }
    dbl(node, "ignitionDelay", f64::NAN)?;
    Ok(())
}

fn some(v: f64) -> Option<f64> {
    if v.is_nan() { None } else { Some(v) }
}

/// ComponentFactory.create.
fn create(t: &mut Tree, node: &Node) -> Res<Id> {
    let kind = str_or(node, "type", "")?;
    let c = match kind.as_str() {
        "nosecone" => {
            let shape = shape_of(&str_or(node, "shape", "ogive")?)?;
            let length = dbl(node, "length", 0.15)?;
            let aft = dbl(node, "aftRadius", 0.025)?;
            let nose = t.new_nose_cone(shape, length, aft);
            t.set_sym_thickness(nose, dbl(node, "thickness", 0.002)?, true);
            if let Some(p) = some(dbl(node, "shapeParameter", f64::NAN)?) {
                t.set_shape_parameter(nose, p);
            }
            t.set_filled(nose, bool_(node, "filled", false)?);
            // Before the shoulder: setFlipped moves a shoulder through the clamping setter.
            t.set_flipped(nose, bool_(node, "flipped", false)?, true);
            if let Some(r) = some(dbl(node, "shoulderRadius", f64::NAN)?) {
                t.set_shoulder_radius(nose, r, false);
            }
            if let Some(l) = some(dbl(node, "shoulderLength", f64::NAN)?) {
                t.set_shoulder_length(nose, l);
            }
            // Always set, after the length: setShoulderLength seeds a new shoulder with the part's wall.
            t.set_shoulder_thickness(nose, dbl(node, "shoulderThickness", 0.0)?);
            t.set_shoulder_capped(nose, bool_(node, "shoulderCapped", false)?);
            if bool_(node, "aftRadiusAuto", false)? {
                t.set_base_radius_automatic(nose, true);
            }
            nose
        }
        "bodytube" => {
            let length = dbl(node, "length", 0.2)?;
            let radius = dbl(node, "outerRadius", 0.025)?;
            let thickness = dbl(node, "thickness", 0.002)?;
            let tube = t.new_body_tube(length, radius, thickness);
            t.set_motor_mount(tube, bool_(node, "motorMount", false)?);
            t.set_motor_overhang(tube, dbl(node, "motorOverhang", 0.0)?);
            default_ignition(node)?;
            t.set_filled(tube, bool_(node, "filled", false)?);
            // After the constructor, which would turn the flag off.
            if bool_(node, "outerRadiusAuto", false)? {
                t.set_tube_outer_radius_automatic(tube, true);
            }
            tube
        }
        "trapezoidfinset" => {
            let fins = count(node, "finCount", 3.0, MAX_FIN_COUNT, 1.0)?;
            let root = dbl(node, "rootChord", 0.05)?;
            let tip = dbl(node, "tipChord", 0.05)?;
            let sweep = dbl(node, "sweep", 0.025)?;
            let height = dbl(node, "height", 0.03)?;
            let f = t.new_trapezoid_fin_set(fins, root, tip, sweep, height);
            t.set_fin_thickness(f, dbl(node, "thickness", 0.003)?);
            t.set_cant_angle(f, dbl(node, "cant", 0.0)?);
            t.set_cross_section(
                f,
                cross_section_of(&str_or(node, "crossSection", "square")?)?,
            );
            f
        }
        "innertube" => {
            let tube = t.new_inner_tube();
            t.set_ring_length(tube, dbl(node, "length", 0.07)?);
            t.set_ring_outer_radius(tube, dbl(node, "outerRadius", 0.0095)?);
            t.set_ring_thickness(tube, dbl(node, "thickness", 0.0005)?);
            t.set_motor_mount(tube, bool_(node, "motorMount", false)?);
            t.set_motor_overhang(tube, dbl(node, "motorOverhang", 0.0)?);
            default_ignition(node)?;
            if let Some(name) = str_opt(node, "cluster")?
                && !name.is_empty()
            {
                let key = cluster_key(&name)
                    .ok_or_else(|| format!("Unknown cluster configuration: {name}"))?;
                t.set_cluster_configuration(tube, key);
                t.set_cluster_scale(tube, dbl(node, "clusterScale", 1.0)?);
                t.set_cluster_rotation(tube, dbl(node, "clusterRotation", 0.0)?);
            }
            // Applies without a cluster too: desktop's split cluster leaves offset single tubes.
            t.set_ring_radial_position(tube, dbl(node, "radialPosition", 0.0)?);
            t.set_ring_radial_direction(tube, dbl(node, "radialDirection", 0.0)?);
            tube
        }
        "tubecoupler" => {
            let tc = t.new_tube_coupler();
            t.set_ring_length(tc, dbl(node, "length", 0.06)?);
            match some(dbl(node, "outerRadius", f64::NAN)?) {
                None => t.set_ring_outer_radius_automatic(tc, true),
                Some(or) => t.set_ring_outer_radius(tc, or),
            }
            t.set_ring_thickness(tc, dbl(node, "thickness", 0.002)?);
            tc
        }
        "centeringring" => {
            let ring = t.new_centering_ring();
            t.set_ring_length(ring, dbl(node, "length", 0.002)?);
            if let Some(or) = some(dbl(node, "outerRadius", f64::NAN)?) {
                t.set_ring_outer_radius(ring, or);
            }
            if let Some(ir) = some(dbl(node, "innerRadius", f64::NAN)?) {
                t.set_ring_inner_radius(ring, ir);
            }
            ring
        }
        "bulkhead" => {
            let b = t.new_bulkhead();
            t.set_ring_length(b, dbl(node, "length", 0.002)?);
            if let Some(or) = some(dbl(node, "outerRadius", f64::NAN)?) {
                t.set_ring_outer_radius(b, or);
            }
            b
        }
        "engineblock" => {
            let eb = t.new_engine_block();
            t.set_ring_length(eb, dbl(node, "length", 0.005)?);
            if let Some(or) = some(dbl(node, "outerRadius", f64::NAN)?) {
                t.set_ring_outer_radius(eb, or);
            }
            t.set_ring_thickness(eb, dbl(node, "thickness", 0.005)?);
            eb
        }
        "launchlug" => {
            let lug = t.new_launch_lug();
            t.set_lug_length(lug, dbl(node, "length", 0.03)?);
            t.set_lug_outer_radius(lug, dbl(node, "outerRadius", 0.005)?);
            t.set_lug_thickness(lug, dbl(node, "thickness", 0.001)?);
            t.set_lug_angle_offset(lug, dbl(node, "angleOffset", PI)?);
            lug
        }
        "railbutton" => {
            let rb = t.new_rail_button();
            if let Some(od) = some(dbl(node, "outerDiameter", f64::NAN)?) {
                t.set_button_outer_diameter(rb, od);
            }
            t.set_button_angle_offset(rb, dbl(node, "angleOffset", PI)?);
            // The height setters clamp against each other: clear base and flange before the total.
            let h = dbl(node, "height", t.button(rb).total_height)?;
            let base = dbl(node, "baseHeight", t.button(rb).base_height)?;
            let flange = dbl(node, "flangeHeight", t.button(rb).flange_height)?;
            t.set_button_base_height(rb, 0.0);
            t.set_button_flange_height(rb, 0.0);
            t.set_button_total_height(rb, h);
            t.set_button_base_height(rb, base);
            t.set_button_flange_height(rb, flange);
            if let Some(d) = some(dbl(node, "innerDiameter", f64::NAN)?) {
                t.set_button_inner_diameter(rb, d);
            }
            if let Some(s) = some(dbl(node, "screwHeight", f64::NAN)?) {
                t.set_button_screw_height(rb, s);
            }
            // astra's own: a protuberance carrier guides nothing.
            t.button_mut(rb).launch_guide = bool_(node, "launchGuide", true)?;
            rb
        }
        "parachute" => {
            let p = t.new_parachute();
            t.set_mass_object_length(p, dbl(node, "length", 0.025)?);
            if let Some(r) = some(dbl(node, "radius", f64::NAN)?) {
                t.set_mass_object_radius(p, r);
            }
            t.set_parachute_diameter(p, dbl(node, "diameter", 0.3)?);
            if let Some(cd) = some(dbl(node, "cd", f64::NAN)?) {
                t.set_recovery_cd(p, cd);
            }
            t.set_parachute_spill_hole(p, dbl(node, "spillHoleDiameter", 0.0)?);
            t.set_line_count(p, count(node, "lineCount", 6.0, MAX_LINE_COUNT, 0.0)?);
            t.set_line_length(p, dbl(node, "lineLength", 0.3)?);
            if let Some(surf) = some(dbl(node, "surfaceDensity", f64::NAN)?) {
                let name = str_or(node, "surfaceMaterialName", "custom")?;
                t.set_material(p, Material::new(MaterialType::Surface, &name, surf));
            }
            if let Some(line) = some(dbl(node, "lineDensity", f64::NAN)?) {
                let name = str_or(node, "lineMaterialName", "custom")?;
                t.set_line_material(p, Material::new(MaterialType::Line, &name, line));
            }
            t.recovery_mut(p).drogue = bool_(node, "drogue", false)?;
            apply_deployment(t, p, node)?;
            p
        }
        "shockcord" => {
            let sc = t.new_shock_cord();
            t.set_mass_object_length(sc, dbl(node, "length", 0.025)?);
            if let Some(r) = some(dbl(node, "radius", f64::NAN)?) {
                t.set_mass_object_radius(sc, r);
            }
            t.set_cord_length(sc, dbl(node, "cordLength", 0.4)?);
            if let Some(line) = some(dbl(node, "lineDensity", f64::NAN)?) {
                let name = str_or(node, "lineMaterialName", "custom")?;
                t.set_material(sc, Material::new(MaterialType::Line, &name, line));
            }
            sc
        }
        "transition" => {
            let tr = t.new_transition();
            t.set_shape_type(tr, shape_of(&str_or(node, "shape", "conical")?)?);
            // Must follow setShapeType, which resets it to the default.
            if let Some(p) = some(dbl(node, "shapeParameter", f64::NAN)?) {
                t.set_shape_parameter(tr, p);
            }
            // Absent keeps setShapeType's default (clipped where clippable), as desktop.
            if let Some(Value::Bool(c)) = node.get("clipped") {
                t.set_clipped(tr, *c);
            }
            t.set_transition_length(tr, dbl(node, "length", 0.075)?);
            let fore = dbl(node, "foreRadius", f64::NAN)?;
            if bool_(node, "foreRadiusAuto", false)? || fore.is_nan() {
                t.set_fore_radius_automatic(tr, true, false);
            } else {
                t.set_fore_radius(tr, fore, true);
            }
            let aft = dbl(node, "aftRadius", f64::NAN)?;
            if bool_(node, "aftRadiusAuto", false)? || aft.is_nan() {
                t.set_aft_radius_automatic(tr, true, false);
            } else {
                t.set_aft_radius(tr, aft, true);
            }
            t.set_sym_thickness(tr, dbl(node, "thickness", 0.002)?, true);
            t.set_filled(tr, bool_(node, "filled", false)?);
            // Unclamped, as desktop's .ork loader: a clamp would cut an automatic end to DEFAULT_RADIUS.
            if let Some(r) = some(dbl(node, "foreShoulderRadius", f64::NAN)?) {
                t.set_fore_shoulder_radius(tr, r, false);
            }
            if let Some(l) = some(dbl(node, "foreShoulderLength", f64::NAN)?) {
                t.set_fore_shoulder_length(tr, l);
            }
            if let Some(r) = some(dbl(node, "aftShoulderRadius", f64::NAN)?) {
                t.set_aft_shoulder_radius(tr, r, false);
            }
            if let Some(l) = some(dbl(node, "aftShoulderLength", f64::NAN)?) {
                t.set_aft_shoulder_length(tr, l);
            }
            // Always set, after the lengths: they seed a new shoulder with the part's wall.
            t.set_fore_shoulder_thickness(tr, dbl(node, "foreShoulderThickness", 0.0)?);
            t.set_aft_shoulder_thickness(tr, dbl(node, "aftShoulderThickness", 0.0)?);
            // The nose cone's single `shoulderCapped` key is the aft fallback.
            t.set_fore_shoulder_capped(tr, bool_(node, "foreShoulderCapped", false)?);
            let fallback = bool_(node, "shoulderCapped", false)?;
            t.set_aft_shoulder_capped(tr, bool_(node, "aftShoulderCapped", fallback)?);
            tr
        }
        "masscomponent" => {
            let m = t.new_mass_component();
            t.set_component_mass(m, dbl(node, "mass", 0.0)?);
            t.set_mass_object_length(m, dbl(node, "length", 0.025)?);
            t.set_mass_object_radius(m, dbl(node, "radius", 0.0125)?);
            check_enum(
                Some(&str_or(node, "massComponentType", "masscomponent")?),
                MASS_COMPONENT_TYPES,
                "mass component type",
                "masscomponent, altimeter, flightcomputer, deploymentcharge, tracker, payload, recoveryhardware, battery",
            )?;
            m
        }
        "ellipticalfinset" => {
            let f = t.new_elliptical_fin_set();
            t.set_fin_count(f, count(node, "finCount", 3.0, MAX_FIN_COUNT, 1.0)?);
            t.set_elliptical_length(f, dbl(node, "rootChord", 0.05)?);
            t.set_elliptical_height(f, dbl(node, "height", 0.05)?);
            t.set_fin_thickness(f, dbl(node, "thickness", 0.003)?);
            t.set_cant_angle(f, dbl(node, "cant", 0.0)?);
            t.set_cross_section(
                f,
                cross_section_of(&str_or(node, "crossSection", "square")?)?,
            );
            f
        }
        "freeformfinset" => {
            let f = t.new_freeform_fin_set();
            t.set_fin_count(f, count(node, "finCount", 3.0, MAX_FIN_COUNT, 1.0)?);
            t.set_fin_thickness(f, dbl(node, "thickness", 0.003)?);
            t.set_cant_angle(f, dbl(node, "cant", 0.0)?);
            t.set_cross_section(
                f,
                cross_section_of(&str_or(node, "crossSection", "square")?)?,
            );
            // JSON carries a non-finite number as null, which is no Double.
            if let Some(Value::Array(list)) = node.get("points") {
                let points = fin_points_of(list)?;
                t.set_points(f, &points, true);
                // The kernel silently rolls a self-intersecting outline back to the default fin.
                if t.is_outline_refused(f) {
                    return Err(format!(
                        "Fin set \"{}\": its outline crosses or touches itself, so it cannot be simulated. Redraw it in the fin editor.",
                        str_or(node, "name", "freeform fin set")?
                    ));
                }
            }
            f
        }
        "tubefinset" => {
            let f = t.new_tube_fin_set();
            t.set_tube_fin_count(f, count(node, "finCount", 6.0, MAX_FIN_COUNT, 1.0)?);
            t.set_tube_fin_length(f, dbl(node, "length", 0.1)?);
            if let Some(or) = some(dbl(node, "outerRadius", f64::NAN)?) {
                t.set_tube_fin_outer_radius(f, or);
            }
            // TubeFinSet is not a FinSet, so the common rotation below misses it.
            let rot = dbl(node, "rotation", 0.0)?;
            if rot != 0.0 {
                t.set_tube_fin_base_rotation(f, rot);
            }
            f
        }
        "streamer" => {
            let st = t.new_streamer();
            t.set_mass_object_length(st, dbl(node, "length", 0.025)?);
            if let Some(r) = some(dbl(node, "radius", f64::NAN)?) {
                t.set_mass_object_radius(st, r);
            }
            t.set_strip_length(st, dbl(node, "stripLength", 0.5)?);
            t.set_strip_width(st, dbl(node, "stripWidth", 0.05)?);
            if let Some(cd) = some(dbl(node, "cd", f64::NAN)?) {
                t.set_recovery_cd(st, cd);
            }
            if let Some(surf) = some(dbl(node, "surfaceDensity", f64::NAN)?) {
                let name = str_or(node, "surfaceMaterialName", "custom")?;
                t.set_material(st, Material::new(MaterialType::Surface, &name, surf));
            }
            t.recovery_mut(st).drogue = bool_(node, "drogue", false)?;
            apply_deployment(t, st, node)?;
            st
        }
        // Placed after attach (applyAssembly): their setters need a parent.
        "podset" => t.new_pod_set(),
        "parallelstage" => t.new_parallel_stage(),
        _ => return Err(format!("Unknown component type: '{kind}'")),
    };

    if let Some(name) = str_opt(node, "name")? {
        t.set_name(c, &name);
    }
    let density = dbl(node, "density", f64::NAN)?;
    if !density.is_nan() && density > 0.0 {
        let m = Material::new(
            MaterialType::Bulk,
            &str_or(node, "materialName", "custom")?,
            density,
        );
        if t.is_external(c) || t.is_ring(c) {
            t.set_material(c, m);
        }
    }
    // Read on every part, but only an external part's is used, and so checked.
    let finish = str_opt(node, "finish")?;
    if let Some(f) = finish
        && t.is_external(c)
    {
        check_enum(
            Some(&f),
            FINISHES,
            "surface finish",
            "rough, roughunfinished, unfinished, normal, smooth, polished, finishpolished, optimum, mirror",
        )?;
        t.bm(c).roughness = finish_roughness(&enum_key(&f)).expect("a known finish");
    }
    // astra's own: a typed roughness, in place of the finish's.
    if let Some(r) = some(dbl(node, "roughness", f64::NAN)?)
        && t.is_external(c)
    {
        if !(0.0..=MAX_ROUGHNESS).contains(&r) {
            return Err(format!(
                "'roughness' is out of range (got {}; the limits are 0.0 and {})",
                java_double(r),
                java_double(MAX_ROUGHNESS)
            ));
        }
        t.bm(c).roughness = r;
    }
    str_opt(node, "comment")?;
    if t.is_fin_set(c) {
        let rot = dbl(node, "rotation", 0.0)?;
        if rot != 0.0 {
            t.set_fin_angle_offset(c, rot);
        }
        let section = str_opt(node, "airfoilSection")?;
        if let Some(s) = &section
            && !AIRFOILS.contains(&s.to_lowercase().as_str())
        {
            return Err(format!("Unknown airfoilSection '{s}'"));
        }
        if let Some(s) = section {
            t.set_airfoil_section(c, Some(s.to_lowercase()));
        }
        t.set_airfoil_le_diamond(c, dbl(node, "airfoilLeDiamond", 0.0)?);
        t.set_airfoil_te_diamond(c, dbl(node, "airfoilTeDiamond", 0.0)?);
        t.set_fin_le_radius(c, dbl(node, "finLeRadius", 0.0)?);
        let fillet_radius = dbl(node, "filletRadius", 0.0)?;
        if fillet_radius > 0.0 {
            t.set_fillet_radius(c, fillet_radius);
        }
        // Kept even at a 0 radius, as desktop does.
        let fillet_density = dbl(node, "filletDensity", f64::NAN)?;
        if !fillet_density.is_nan() && fillet_density > 0.0 {
            let name = str_or(node, "filletMaterialName", "custom")?;
            t.set_fillet_material(c, Material::new(MaterialType::Bulk, &name, fillet_density));
        }
    }
    // LineInstanceable and not RingInstanceable.
    let line = match &t.nodes[c].k {
        Kind::Ring(r) => matches!(
            r.kind,
            super::rings::RingKind::CenteringRing | super::rings::RingKind::Bulkhead
        ),
        Kind::Lug(_) | Kind::Button(_) => true,
        _ => false,
    };
    if line {
        let n = count(node, "instanceCount", 1.0, MAX_INSTANCE_COUNT, 1.0)?;
        let sep = dbl(node, "instanceSeparation", f64::NAN)?;
        match t.nodes[c].k {
            Kind::Lug(_) => {
                t.set_lug_instance_count(c, n);
                if let Some(s) = some(sep) {
                    t.set_lug_instance_separation(c, s);
                }
            }
            Kind::Button(_) => {
                t.set_button_instance_count(c, n);
                if let Some(s) = some(sep) {
                    t.set_button_instance_separation(c, s);
                }
            }
            _ => {
                t.set_ring_instance_count(c, n);
                if let Some(s) = some(sep) {
                    t.set_ring_instance_separation(c, s);
                }
            }
        }
    }
    if t.is_ring(c) {
        t.set_ring_radial_position(c, dbl(node, "radialPosition", 0.0)?);
        t.set_ring_radial_direction(c, dbl(node, "radialDirection", 0.0)?);
    } else if t.is_mass_object(c) {
        t.set_mass_object_radial_position(c, dbl(node, "radialPosition", 0.0)?);
        t.set_mass_object_radial_direction(c, dbl(node, "radialDirection", 0.0)?);
    }
    // After the explicit radii, which turn the flag off. A ring with no outer radius is automatic as well:
    // set_ring_inner_radius, with no parent yet, froze it at the bore.
    let bare_ring = matches!(&t.nodes[c].k, Kind::Ring(r) if r.kind == super::rings::RingKind::CenteringRing)
        && dbl(node, "outerRadius", f64::NAN)?.is_nan();
    if bool_(node, "outerRadiusAuto", false)? || bare_ring {
        match &t.nodes[c].k {
            Kind::Ring(r) if !r.is_inner_tube() => t.set_ring_outer_radius_automatic(c, true),
            Kind::TubeFins(_) => t.set_tube_fin_outer_radius_automatic(c, true),
            _ => {}
        }
    }
    let is_centering_ring =
        matches!(&t.nodes[c].k, Kind::Ring(r) if r.kind == super::rings::RingKind::CenteringRing);
    if is_centering_ring && bool_(node, "innerRadiusAuto", false)? {
        t.set_ring_inner_radius_automatic(c, true);
    }
    if t.is_mass_object(c) && bool_(node, "radiusAuto", false)? {
        t.set_mass_object_radius_automatic(c, true);
    }
    if t.is_recovery_device(c) && bool_(node, "cdAuto", false)? {
        t.set_recovery_cd_automatic(c, true);
    }
    if t.is_parachute(c) && bool_(node, "lineLengthAuto", false)? {
        t.set_line_length_automatic(c, true);
    }
    if t.is_shock_cord(c) && bool_(node, "cordLengthAuto", false)? {
        t.set_cord_length_automatic(c, true);
    }
    apply_overrides(t, c, node)?;
    // An assembly is placed by applyAssembly once it has a parent.
    if let Some(position) = obj(node, "position")
        && !t.is_ring_assembly(c)
    {
        let method = axial_method_of(&str_or(position, "method", "top")?)?;
        t.set_axial_method(c, method);
        t.set_axial_offset(c, dbl(position, "offset", 0.0)?);
    }
    Ok(c)
}

/// ComponentFactory.applyOverrides.
fn apply_overrides(t: &mut Tree, c: Id, node: &Node) -> Res<()> {
    if let Some(m) = some(dbl(node, "overrideMass", f64::NAN)?) {
        t.set_override_mass(c, m);
        t.set_mass_overridden(c, true);
    }
    if let Some(x) = some(dbl(node, "overrideCGX", f64::NAN)?) {
        t.set_override_cgx(c, x);
        t.set_cg_overridden(c, true);
    }
    if let Some(cd) = some(dbl(node, "overrideCD", f64::NAN)?) {
        t.set_override_cd(c, cd);
        t.bm(c).cd_overridden = true;
    }
    if bool_(node, "overrideSubcomponentsMass", false)? {
        t.set_subcomponents_overridden_mass(c, true);
    }
    if bool_(node, "overrideSubcomponentsCG", false)? {
        t.set_subcomponents_overridden_cg(c, true);
    }
    if bool_(node, "overrideSubcomponentsCD", false)? {
        t.bm(c).override_subcomponents_cd = true;
    }
    // astra's own: set only by the fairing and drag bump carriers (attachments.rs).
    let mode = str_opt(node, "cdBodyMode")?;
    if let Some(mode) = mode.as_deref()
        && (mode == "ratio" || mode == "scaled")
    {
        let includes_base = bool_(node, "cdBodyIncludesBase", true)?;
        let ratio = dbl(node, "cdBodyRatio", f64::NAN)?;
        let reference_radius = dbl(node, "cdReferenceRadius", f64::NAN)?;
        let cd_body = &mut t.bm(c).cd_body;
        cd_body.mode = if mode == "ratio" {
            CD_BODY_RATIO
        } else {
            CD_BODY_SCALED
        };
        cd_body.includes_base = includes_base;
        cd_body.ratio = ratio;
        cd_body.reference_radius = reference_radius;
    }
    Ok(())
}

/// ComponentFactory.attachChildren.
fn attach_children(t: &mut Tree, parent: Id, node: &Node, ids: &mut Ids) -> Res<()> {
    for kid in children(node)? {
        let child = create(t, &kid)?;
        t.add_child(parent, child)?;
        apply_wall_thickness(t, child, &kid)?;
        if t.is_ring_assembly(child) {
            apply_assembly(t, child, &kid)?;
        }
        if t.is_fin_set(child) {
            apply_fin_tabs(t, child, &kid)?;
        }
        if let Some(id) = str_opt(&kid, "id")? {
            ids.set(id, child);
        }
        attach_children(t, child, &kid, ids)?;
    }
    Ok(())
}

/// setThickness clamps against an automatic outer radius that resolves only after addChild.
fn apply_wall_thickness(t: &mut Tree, child: Id, node: &Node) -> Res<()> {
    match &t.nodes[child].k {
        Kind::Ring(r) if r.kind == super::rings::RingKind::TubeCoupler => {
            t.set_ring_thickness(child, dbl(node, "thickness", 0.002)?)
        }
        Kind::Ring(r) if r.kind == super::rings::RingKind::EngineBlock => {
            t.set_ring_thickness(child, dbl(node, "thickness", 0.005)?)
        }
        Kind::TubeFins(_) => {
            if let Some(th) = some(dbl(node, "thickness", f64::NAN)?) {
                t.set_tube_fin_thickness(child, th);
            }
        }
        _ => {}
    }
    Ok(())
}

/// ComponentFactory.applyAssembly: after addChild, since these setters read the parent.
fn apply_assembly(t: &mut Tree, child: Id, node: &Node) -> Res<()> {
    t.set_assembly_instance_count(
        child,
        count(node, "instanceCount", 2.0, MAX_INSTANCE_COUNT, 1.0)?,
    );
    t.set_radius_method(
        child,
        radius_method_of(&str_or(node, "radiusMethod", "relative")?)?,
    );
    t.set_radius_offset(child, dbl(node, "radiusOffset", 0.0)?);
    t.set_assembly_angle_offset(child, dbl(node, "angleOffset", 0.0)?);
    if t.is_parallel(child) {
        angle_method_of(&str_or(node, "angleMethod", "relative")?)?;
        t.set_angle_method(child);
    }
    if let Some(position) = obj(node, "position") {
        let method = axial_method_of(&str_or(position, "method", "bottom")?)?;
        t.set_axial_method(child, method);
        t.set_axial_offset(child, dbl(position, "offset", 0.0)?);
    }
    if t.is_parallel(child) {
        check_separation(t, child, node)?;
    }
    Ok(())
}

/// ComponentFactory's freeform `points`: [[x, y], ...] numbers, 3 to 10000 of them, each within MAX_MAGNITUDE.
fn fin_points_of(list: &[Value]) -> Res<Vec<Pt>> {
    if list.len() > MAX_FIN_POINTS {
        return Err(format!(
            "freeformfinset has {} points; the limit is {MAX_FIN_POINTS}",
            list.len()
        ));
    }
    let mut pts = Vec::with_capacity(list.len());
    for (i, row) in list.iter().enumerate() {
        let finite = |v: Option<&Value>| v.and_then(Value::as_f64).filter(|f| f.is_finite());
        let (x, y) = match row {
            Value::Array(r) if r.len() >= 2 => match (finite(r.first()), finite(r.get(1))) {
                (Some(x), Some(y)) => (x, y),
                _ => return Err("freeformfinset points must be [[x,y],...] numbers".into()),
            },
            _ => return Err("freeformfinset points must be [[x,y],...] numbers".into()),
        };
        if x.abs() > MAX_MAGNITUDE || y.abs() > MAX_MAGNITUDE {
            return Err(format!(
                "freeformfinset point {i} is out of range (the limit is {})",
                java_double(MAX_MAGNITUDE)
            ));
        }
        pts.push(Pt { x, y });
    }
    if pts.len() < 3 {
        return Err("freeformfinset needs at least 3 points".into());
    }
    Ok(pts)
}

fn radius_method_of(name: &str) -> Res<RadiusMethod> {
    RadiusMethod::from_key(&enum_key(name))
        .ok_or_else(|| unknown_name("radius method", name, "relative, free, surface, coaxial"))
}

fn angle_method_of(name: &str) -> Res<()> {
    match enum_key(name).as_str() {
        "relative" | "fixed" | "mirrorxy" => Ok(()),
        _ => Err(unknown_name(
            "angle method",
            name,
            "relative, fixed, mirror_xy",
        )),
    }
}

/// Post-attach: setTabHeight clamps against the parent body radius.
fn apply_fin_tabs(t: &mut Tree, fins: Id, node: &Node) -> Res<()> {
    let tab_height = dbl(node, "tabHeight", 0.0)?;
    let tab_length = dbl(node, "tabLength", 0.0)?;
    if tab_height <= 0.0 || tab_length <= 0.0 {
        return Ok(());
    }
    t.set_tab_offset_method(
        fins,
        axial_method_of(&str_or(node, "tabOffsetMethod", "middle")?)?,
    );
    t.set_tab_length(fins, tab_length, true);
    t.set_tab_offset(fins, dbl(node, "tabOffset", 0.0)?);
    t.set_tab_height(fins, tab_height, true);
    Ok(())
}

/// Desktop parity: its .ork loader reads `<isflipped>` last, after attach.
fn settle_flipped_shoulders(t: &mut Tree, node: &Node, ids: &Ids) -> Res<()> {
    for kid in children(node)? {
        let c = str_opt(&kid, "id")?.and_then(|id| ids.get(&id));
        if let Some(c) = c
            && t.is_nose(c)
            && t.is_flipped(c)
        {
            if let Some(r) = some(dbl(&kid, "shoulderRadius", f64::NAN)?) {
                t.set_shoulder_radius(c, r, true);
            }
            t.set_shoulder_thickness(c, dbl(&kid, "shoulderThickness", 0.0)?);
        }
        settle_flipped_shoulders(t, &kid, ids)?;
    }
    Ok(())
}

/// Reapplied once built, parents first: until then "bottom 0" in a nose cone is its tip, and the wall clamps to 0.
/// By place in the tree, not by id, which a node may leave out.
fn settle_ring_walls(t: &mut Tree, parent: Id, node: &Node) -> Res<()> {
    for (child, kid) in t.children(parent).into_iter().zip(children(node)?) {
        if matches!(&t.nodes[child].k, Kind::Ring(_)) {
            apply_wall_thickness(t, child, &kid)?;
        }
        settle_ring_walls(t, child, &kid)?;
    }
    Ok(())
}

/// Reapplied once built: the build clamp used a radius that may not have settled.
fn settle_fin_tabs(t: &mut Tree, node: &Node, ids: &Ids) -> Res<()> {
    for kid in children(node)? {
        let c = str_opt(&kid, "id")?.and_then(|id| ids.get(&id));
        if let Some(c) = c
            && t.is_fin_set(c)
            && dbl(&kid, "tabHeight", 0.0)? > 0.0
            && dbl(&kid, "tabLength", 0.0)? > 0.0
        {
            // Zeroed first: setTabHeight returns early on an unchanged depth.
            t.set_tab_height(c, 0.0, false);
            t.set_tab_height(c, dbl(&kid, "tabHeight", 0.0)?, true);
        }
        settle_fin_tabs(t, &kid, ids)?;
    }
    Ok(())
}

/// Object.is.
fn same(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a.to_bits() == b.to_bits()
}

/// OpenRocketEngine.settleAutoRadii: read every body part's radii until a pass moves none.
fn settle_auto_radii(t: &mut Tree) {
    let parts: Vec<Id> = t
        .iterate(t.rocket, true)
        .into_iter()
        .filter(|&c| t.is_symmetric(c))
        .collect();
    let mut last: Option<Vec<f64>> = None;
    for _ in 0..=parts.len() {
        let mut radii = Vec::with_capacity(parts.len() * 2);
        for &p in &parts {
            let fore = t.get_fore_radius(p);
            radii.push(fore);
            let aft = t.get_aft_radius(p);
            radii.push(aft);
        }
        if let Some(before) = &last
            && before.len() == radii.len()
            && radii.iter().zip(before).all(|(a, b)| same(*a, *b))
        {
            return;
        }
        last = Some(radii);
    }
}

/// OpenRocketEngine.applySeparationConfig: the nozzle exit diameter, and the stage's StageSeparationConfiguration.
fn check_separation(t: &mut Tree, stage: Id, node: &Node) -> Res<()> {
    let nozzle = json_dbl(node, "nozzleExitDiameter", f64::NAN)?;
    if !nozzle.is_nan() && nozzle > 0.0 {
        t.stage_data_mut(stage).nozzle_exit_diameter = nozzle;
    }
    // mmrocket-sim's "nozzle effects off for this stage" (a stage exit of 0 in its files), which only the MMRocket model
    // reads. Its own key: an exit of 0 here is a blank, as it is for desktop and engine-java.
    t.stage_data_mut(stage).nozzle_off = bool_(node, "nozzleOff", false)?;
    let event = str_opt(node, "separationEvent")?;
    let delay = json_dbl(node, "separationDelay", f64::NAN)?;
    let altitude = json_dbl(node, "separationAltitude", f64::NAN)?;
    if !delay.is_nan() && !delay.is_finite() {
        return Err(format!(
            "separationDelay must be finite (got {})",
            super::text::js_number(delay)
        ));
    }
    if let Some(e) = &event
        && !SEPARATION_EVENTS.contains(&enum_key(e).as_str())
    {
        return Err(format!("Unknown separation event: {e}"));
    }
    let s = t.stage_data_mut(stage);
    if let Some(e) = event {
        s.separation_event = enum_key(&e);
    }
    if !delay.is_nan() && !equals(s.separation_delay, delay) {
        s.separation_delay = delay;
    }
    if !altitude.is_nan() && !equals(s.separation_altitude, altitude) {
        s.separation_altitude = altitude;
    }
    Ok(())
}

/// App id to part, stages included: a later part with the same id takes it over, as a Map's set does.
#[derive(Default)]
pub struct Ids {
    order: Vec<String>,
    map: HashMap<String, Id>,
}

impl Ids {
    fn set(&mut self, id: String, c: Id) {
        if !self.map.contains_key(&id) {
            self.order.push(id.clone());
        }
        self.map.insert(id, c);
    }

    pub fn get(&self, id: &str) -> Option<Id> {
        self.map.get(id).copied()
    }

    /// The entries in insertion order.
    pub fn entries(&self) -> impl Iterator<Item = (&str, Id)> {
        self.order.iter().map(|k| (k.as_str(), self.map[k]))
    }
}

/// OpenRocketEngine.buildRocket: stage 0 is the sustainer, as on the desktop.
pub fn build_rocket(tree: &Value) -> Res<(Tree, Ids)> {
    let empty = Map::new();
    let tree_node = tree.as_object().unwrap_or(&empty);
    let mut t = Tree::new();
    let rocket = t.rocket;
    if let Some(name) = str_opt(tree_node, "name")? {
        t.set_name(rocket, &name);
    }
    let comps = raw(tree_node, "components");
    if let Some(c) = comps
        && !c.is_array()
    {
        return Err(format!(
            "'components' must be a list, got {}",
            java_class(Some(c))
        ));
    }
    // Before any part is built: the size check is what keeps a crafted file from stalling the build.
    let root = with_children(comps);
    check_size(&root)?;
    let top_level = children(&root)?;
    let staged = top_level
        .iter()
        .any(|o| o.get("type").and_then(Value::as_str) == Some("stage"));
    let mut ids = Ids::default();
    if staged {
        for stage_node in &top_level {
            if stage_node.get("type").and_then(Value::as_str) != Some("stage") {
                return Err(
                    "Top level mixes stage and component nodes: with stages, EVERY top-level node must be a stage"
                        .into(),
                );
            }
            let stage = t.new_stage();
            if let Some(name) = str_opt(stage_node, "name")? {
                t.set_name(stage, &name);
            }
            t.add_child(rocket, stage)?;
            if let Some(id) = str_opt(stage_node, "id")? {
                ids.set(id, stage);
            }
            check_separation(&mut t, stage, stage_node)?;
            attach_children(&mut t, stage, stage_node, &mut ids)?;
            apply_overrides(&mut t, stage, stage_node)?;
        }
    } else {
        let first = t.new_stage();
        t.add_child(rocket, first)?;
        attach_children(&mut t, first, &root, &mut ids)?;
    }

    t.enable_events();
    settle_auto_radii(&mut t);
    // Must follow enableEvents: only then do middle/bottom parts sit at their true station.
    let roots: Vec<Node> = if staged { top_level } else { vec![root] };
    for (stage, r) in t.children(rocket).into_iter().zip(&roots) {
        settle_ring_walls(&mut t, stage, r)?;
        settle_flipped_shoulders(&mut t, r, &ids)?;
        settle_fin_tabs(&mut t, r, &ids)?;
    }
    Ok((t, ids))
}
