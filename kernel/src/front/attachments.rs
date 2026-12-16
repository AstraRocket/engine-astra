//! mmrocket-sim's fairing (`fairing`) and drag bump (`protuberance`), turned into the parts astra builds, as
//! mmrocket-sim's treeModel.engineTree turns them into the carriers its patched kernel flies. The carriers' drag is
//! flown by the kernel's CD_BODY_* overrides.
use super::math::{jmax, jmin, jpow, jround};
use core::f64::consts::PI;
use serde_json::{Map, Value, json};

/// Hoerner's frontal-area drag coefficients for a fairing's ends (mmrocket-sim FAIRING_CD_FRONTAL).
fn fairing_cd_frontal(end: &str) -> Option<f64> {
    match end {
        "streamlined" => Some(0.25),
        "halfround" => Some(0.55),
        "box" => Some(1.05),
        _ => None,
    }
}

fn num(n: &Map<String, Value>, key: &str, fallback: f64) -> f64 {
    match n.get(key).and_then(Value::as_f64) {
        Some(v) if v.is_finite() => v,
        _ => fallback,
    }
}

fn as_end(v: Option<&Value>) -> Option<&'static str> {
    match v.and_then(Value::as_str) {
        Some("streamlined") => Some("streamlined"),
        Some("halfround") => Some("halfround"),
        Some("box") => Some("box"),
        _ => None,
    }
}

/// A fairing's two ends, as mmrocket-sim's shroudEnds reads them: each its own key, else the older single
/// `fairingShape` both ends share, else half-round.
pub fn fairing_ends(n: &Map<String, Value>) -> (&'static str, &'static str) {
    let legacy = as_end(n.get("fairingShape")).unwrap_or("halfround");
    (
        as_end(n.get("fairingForeShape")).unwrap_or(legacy),
        as_end(n.get("fairingAftShape")).unwrap_or(legacy),
    )
}

/// The radius a body part sets the reference by, or none.
fn body_radius(n: &Map<String, Value>) -> Option<f64> {
    match n.get("type").and_then(Value::as_str) {
        Some("bodytube") => Some(num(n, "outerRadius", 0.025)),
        Some("nosecone") => Some(num(n, "aftRadius", 0.025)),
        Some("transition") => Some(jmax(
            num(n, "foreRadius", 0.025),
            num(n, "aftRadius", 0.025),
        )),
        _ => None,
    }
}

/// The kernel's reference radius (ReferenceType.MAXIMUM): the largest body radius; 0.005 m when under half a mm.
fn reference_radius(nodes: &[Value]) -> f64 {
    fn walk(list: &[Value], r: &mut f64) {
        for v in list {
            let Value::Object(n) = v else { continue };
            if let Some(own) = body_radius(n)
                && own > *r
            {
                *r = own;
            }
            if let Some(Value::Array(children)) = n.get("children") {
                walk(children, r);
            }
        }
    }
    let mut r = 0.0;
    walk(nodes, &mut r);
    if 2.0 * r < 0.001 { 0.005 } else { r }
}

/// A fairing's frontal area on a tube of radius R: its W×H face plus the crescent between its flat underside and the tube.
pub fn surface_bump_frontal_area(r: f64, w: f64, h: f64) -> f64 {
    if !(r > 0.0 && w > 0.0 && h > 0.0) {
        return w * h;
    }
    let a = jmin(w / 2.0, r);
    let gap = 2.0 * a * r - r * r * libm::asin(a / r) - a * f64::sqrt(r * r - a * a);
    w * h + gap
}

/// JavaScript's truthiness, for `!raw`.
fn truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0 && !f.is_nan()),
        Some(Value::String(s)) => !s.is_empty(),
        Some(_) => true,
    }
}

/// mmrocket-sim's position for its parts: middle of the parent when none is stated; a stated one as the host reads it.
fn part_position(n: &Map<String, Value>) -> (String, f64, Option<Value>) {
    let raw = n.get("position");
    if !truthy(raw) {
        return ("middle".into(), 0.0, None);
    }
    let obj = raw.and_then(Value::as_object);
    let stated = obj
        .and_then(|o| o.get("method"))
        .and_then(Value::as_str)
        .map(str::to_lowercase)
        .unwrap_or_default();
    let method = if ["top", "middle", "bottom", "absolute", "after"].contains(&stated.as_str()) {
        stated
    } else {
        "top".into()
    };
    let offset = match obj.and_then(|o| o.get("offset")).and_then(Value::as_f64) {
        Some(v) if v.is_finite() => v,
        _ => 0.0,
    };
    let ork = obj
        .and_then(|o| o.get("ork"))
        .filter(|v| truthy(Some(v)))
        .cloned();
    (method, offset, ork)
}

/// Keys a carrier keeps of its part: who it is, and how it is drawn or ignored.
fn identity(n: &Map<String, Value>) -> Map<String, Value> {
    let mut out = Map::new();
    out.insert("type".into(), n.get("type").cloned().unwrap_or(Value::Null));
    for key in ["id", "name", "finish", "roughness", "ignored"] {
        if let Some(v) = n.get(key) {
            out.insert(key.into(), v.clone());
        }
    }
    out
}

fn position_value(method: String, offset: f64, ork: Option<Value>) -> Value {
    let mut p = Map::new();
    p.insert("method".into(), Value::String(method));
    p.insert("offset".into(), json!(offset));
    if let Some(ork) = ork {
        p.insert("ork".into(), ork);
    }
    Value::Object(p)
}

/// A fairing as mmrocket-sim flies it: a one-fin freeform strake of its outline, carrying its drag and mass.
fn fairing_carrier(
    n: &Map<String, Value>,
    parent: Option<&Map<String, Value>>,
    r_ref: f64,
) -> Option<Value> {
    let length = num(n, "length", 0.08);
    let width = num(n, "width", 0.025);
    let height = num(n, "height", 0.02);
    if !(length > 0.0 && height > 0.0 && width > 0.0) {
        return None;
    }
    let (fore, aft) = fairing_ends(n);
    let cd =
        (fairing_cd_frontal(fore).unwrap_or(0.55) + fairing_cd_frontal(aft).unwrap_or(0.55)) / 2.0;
    let rf = if fore == "streamlined" {
        0.3 * length
    } else {
        0.0
    };
    let ra = if aft == "streamlined" {
        0.3 * length
    } else {
        0.0
    };
    let mount = parent.and_then(body_radius).unwrap_or(0.0);
    let area = surface_bump_frontal_area(mount, width, height);
    let mut c = identity(n);
    c.insert("type".into(), json!("freeformfinset"));
    c.insert("finCount".into(), json!(1));
    c.insert("thickness".into(), json!(width));
    c.insert("crossSection".into(), json!("rounded"));
    c.insert(
        "points".into(),
        json!([[0, 0], [rf, height], [length - ra, height], [length, 0]]),
    );
    c.insert("rotation".into(), json!(num(n, "angleOffset", 0.0)));
    let (method, offset, ork) = part_position(n);
    c.insert("position".into(), position_value(method, offset, ork));
    c.insert(
        "overrideMass".into(),
        json!(jmax(0.0, num(n, "mass", 0.03))),
    );
    c.insert(
        "overrideCD".into(),
        json!((cd * area) / (PI * r_ref * r_ref)),
    );
    c.insert("cdBodyMode".into(), json!("scaled"));
    c.insert("cdBodyIncludesBase".into(), json!(true));
    c.insert("cdReferenceRadius".into(), json!(r_ref));
    Some(Value::Object(c))
}

/// angleOffset brought into (-pi, pi], as mmrocket-sim's reducePi.
fn reduce_pi_mm(a: f64) -> f64 {
    let mut v = a % (2.0 * PI);
    if v > PI {
        v -= 2.0 * PI;
    }
    if v <= -PI {
        v += 2.0 * PI;
    }
    v
}

/// A drag bump as mmrocket-sim flies it: a rail button that guides nothing, at the bump's center, carrying its drag.
fn protuberance_carrier(n: &Map<String, Value>, r_ref: f64) -> Value {
    let width = num(n, "width", 0.02);
    let height = num(n, "height", 0.01);
    let length = num(n, "length", 0.06);
    let count = jmax(1.0, jround(num(n, "count", 1.0)));
    let cls = match n.get("dragClass").and_then(Value::as_str) {
        Some("streamlined") => "streamlined",
        Some("plate") => "plate",
        _ => "streamlinedbase",
    };
    let typed = num(n, "cdFrontal", f64::NAN);
    let area = width * height * count;
    let a_ref = PI * r_ref * r_ref;
    let od = jmin(0.05, jmax(0.001, f64::sqrt(jmax(area, 1e-8))));
    // The carrier sits at the bump's center: a top or absolute offset moves down half the length, a bottom one up.
    let (method, at_offset, _) = part_position(n);
    let offset = match method.as_str() {
        "top" | "absolute" => at_offset + length / 2.0,
        "bottom" => at_offset - length / 2.0,
        _ => at_offset,
    };
    let mut c = identity(n);
    c.insert("type".into(), json!("railbutton"));
    c.insert("launchGuide".into(), json!(false));
    c.insert("outerDiameter".into(), json!(od));
    c.insert("position".into(), position_value(method, offset, None));
    c.insert(
        "angleOffset".into(),
        json!(reduce_pi_mm(num(n, "angleOffset", 0.0))),
    );
    c.insert("overrideMass".into(), json!(jmax(0.0, num(n, "mass", 0.0))));
    c.insert("cdReferenceRadius".into(), json!(r_ref));
    if typed > 0.0 {
        c.insert("overrideCD".into(), json!((typed * area) / a_ref));
        return Value::Object(c);
    }
    if cls == "plate" {
        let angle = jmin(PI / 2.0, jmax(0.0, num(n, "plateAngle", PI / 4.0)));
        c.insert(
            "overrideCD".into(),
            json!((1.17 * jpow(super::crmath::sin(angle), 2.0) * area) / a_ref),
        );
        return Value::Object(c);
    }
    // A streamlined bump has the airframe's own drag per unit of frontal area, its base drag counted when it has one.
    let k = if cls == "streamlined" { 0.311 } else { 0.354 };
    c.insert("overrideCD".into(), json!((k * area) / a_ref));
    c.insert("cdBodyMode".into(), json!("ratio"));
    c.insert("cdBodyRatio".into(), json!(area / a_ref));
    c.insert("cdBodyIncludesBase".into(), json!(cls == "streamlinedbase"));
    Value::Object(c)
}

fn is_attachment(n: &Map<String, Value>) -> bool {
    matches!(
        n.get("type").and_then(Value::as_str),
        Some("fairing" | "protuberance")
    )
}

fn has_part(nodes: Option<&Value>) -> bool {
    let Some(Value::Array(list)) = nodes else {
        return false;
    };
    list.iter()
        .any(|n| matches!(n, Value::Object(o) if is_attachment(o) || has_part(o.get("children"))))
}

fn lower(nodes: &[Value], parent: Option<&Map<String, Value>>, r_ref: f64) -> Vec<Value> {
    let mut out = Vec::new();
    for v in nodes {
        let Value::Object(n) = v else {
            out.push(v.clone());
            continue;
        };
        match n.get("type").and_then(Value::as_str) {
            Some("fairing") => out.extend(fairing_carrier(n, parent, r_ref)),
            Some("protuberance") => out.push(protuberance_carrier(n, r_ref)),
            _ => match n.get("children") {
                Some(Value::Array(children)) => {
                    let mut m = n.clone();
                    m.insert(
                        "children".into(),
                        Value::Array(lower(children, Some(n), r_ref)),
                    );
                    out.push(Value::Object(m));
                }
                _ => out.push(v.clone()),
            },
        }
    }
    out
}

/// The tree as astra builds it: each fairing and drag bump replaced by its carrier. A fairing with no length or height
/// is left out. The same tree when it has neither; anything malformed is left for the factory to refuse.
pub fn with_attachment_carriers(tree: &Value) -> Value {
    let components = tree.get("components");
    if !has_part(components) {
        return tree.clone();
    }
    let Some(Value::Array(list)) = components else {
        return tree.clone();
    };
    let r_ref = reference_radius(list);
    let mut t = tree.clone();
    if let Value::Object(m) = &mut t {
        m.insert("components".into(), Value::Array(lower(list, None, r_ref)));
    }
    t
}
