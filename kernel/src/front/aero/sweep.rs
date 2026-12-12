//! The aero sweep (OpenRocketEngine.getAeroSweep): the facade's option handling and Mach list, the kernel's sweep of
//! the compiled model, and the result in the facade's shape: whole-rocket CP, CNa and drag power off and on, and each
//! part's drag, roll and CP per Mach number. Non-finite cells are None, the JSON null the facade writes them as.
//! Refusals are the facade's, numbers in them written as Java writes a double.
use super::compile::{CompiledAero, compile_aero};
use crate::aero::sweep::{SweepAngles, sweep};
use crate::front::fins::FinShape;
use crate::front::text::java_double;
use crate::front::tree::{Id, Tree};
use crate::layout::SweepPoint;
use serde_json::Value;

/// OpenRocketEngine.MAX_SWEEP_POINTS.
const MAX_SWEEP_POINTS: f64 = 20000.0;
/// ComponentFactory.MAX_MAGNITUDE.
const MAX_MAGNITUDE: f64 = 1e6;

/// Math.toRadians and toDegrees as java.lang.Math defines them.
const DEGREES_TO_RADIANS: f64 = 0.017453292519943295;
const RADIANS_TO_DEGREES: f64 = 57.29577951308232;

pub fn to_radians(deg: f64) -> f64 {
    deg * DEGREES_TO_RADIANS
}

pub fn to_degrees(rad: f64) -> f64 {
    rad * RADIANS_TO_DEGREES
}

/// A number as the facade reads it from JSON (JsonLite.dbl): absent or not a number, the default applies.
fn json_double(options: &Value, key: &str, fallback: f64) -> f64 {
    options
        .get(key)
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite())
        .unwrap_or(fallback)
}

/// The facade writes NaN and infinity as JSON null.
fn cell(v: f64) -> Option<f64> {
    v.is_finite().then_some(v)
}

fn cells(vs: &[f64]) -> Vec<Option<f64>> {
    vs.iter().map(|&v| cell(v)).collect()
}

/// The power-off or power-on drag series.
#[derive(Clone, Debug, Default)]
pub struct DragSeries {
    pub total: Vec<Option<f64>>,
    pub friction: Vec<Option<f64>>,
    pub pressure: Vec<Option<f64>>,
    pub base: Vec<Option<f64>>,
}

/// One part's series, keyed by the host's node id.
#[derive(Clone, Debug, Default)]
pub struct SweepComponent {
    pub key: String,
    pub name: String,
    pub cd: Vec<Option<f64>>,
    pub cd_instance: Vec<Option<f64>>,
    pub instances: usize,
    pub type_name: &'static str,
    pub friction: Vec<Option<f64>>,
    pub pressure: Vec<Option<f64>>,
    pub base: Vec<Option<f64>>,
    pub roll_force: Vec<Option<f64>>,
    pub roll_damp: Vec<Option<f64>>,
    pub cna: Vec<Option<f64>>,
    pub cp: Vec<Option<f64>>,
}

/// The contract's AeroSweep.
#[derive(Clone, Debug, Default)]
pub struct AeroSweep {
    pub machs: Vec<Option<f64>>,
    pub has_nozzle: bool,
    pub non_finite: usize,
    pub cp: Vec<Option<f64>>,
    pub cna: Vec<Option<f64>>,
    pub power_off: DragSeries,
    pub power_on: DragSeries,
    pub components: Vec<SweepComponent>,
}

/// getClass().getSimpleName() of the parts a sweep reports.
fn type_name(t: &Tree, c: Id) -> &'static str {
    if t.is_nose(c) {
        "NoseCone"
    } else if t.is_transition(c) {
        "Transition"
    } else if t.is_body_tube(c) {
        "BodyTube"
    } else if t.is_fin_set(c) {
        match t.fin(c).shape {
            FinShape::Trapezoid { .. } => "TrapezoidFinSet",
            FinShape::Elliptical { .. } => "EllipticalFinSet",
            FinShape::Freeform { .. } => "FreeformFinSet",
        }
    } else if t.is_tube_fins(c) {
        "TubeFinSet"
    } else if t.is_lug(c) {
        "LaunchLug"
    } else if t.is_button(c) {
        "RailButton"
    } else {
        ""
    }
}

/// getAeroSweepImpl's options: defaults, checks and the Mach list.
fn sweep_points(options: &Value) -> Result<Vec<SweepPoint>, String> {
    let mach_min = json_double(options, "machMin", 0.05);
    let mach_max = json_double(options, "machMax", 3.0);
    let mut mach_step = json_double(options, "machStep", 0.05);
    if mach_step.is_nan() || mach_step <= 0.0 {
        mach_step = 0.05;
    }
    if !mach_min.is_finite() || !mach_max.is_finite() || mach_max < mach_min {
        return Err(format!(
            "aero sweep needs finite machMin <= machMax (got {}..{})",
            java_double(mach_min),
            java_double(mach_max)
        ));
    }
    let quotient = (mach_max - mach_min) / mach_step;
    if !quotient.is_finite() || quotient > MAX_SWEEP_POINTS {
        let about = if quotient.is_finite() {
            format!("about {}", java_double(quotient))
        } else {
            "an infinite number of".to_string()
        };
        return Err(format!(
            "aero sweep of {}..{} step {} needs {about} points, over the 20000 limit",
            java_double(mach_min),
            java_double(mach_max),
            java_double(mach_step)
        ));
    }
    let n = libm::floor(quotient) as i64 + 1;
    if n as f64 > MAX_SWEEP_POINTS {
        return Err(format!(
            "aero sweep of {}..{} step {} needs {n} points, over the 20000 limit",
            java_double(mach_min),
            java_double(mach_max),
            java_double(mach_step)
        ));
    }
    let mut table: Option<(Vec<f64>, Vec<f64>)> = None;
    match options.get("machAlt") {
        None | Some(Value::Null) => {}
        Some(Value::Array(rows)) => {
            if !rows.is_empty() {
                let mut machs = Vec::with_capacity(rows.len());
                let mut altitudes = Vec::with_capacity(rows.len());
                for (i, row) in rows.iter().enumerate() {
                    let pair = row.as_array().filter(|r| r.len() >= 2).and_then(|r| {
                        let m = r[0].as_f64().filter(|v| v.is_finite())?;
                        let a = r[1].as_f64().filter(|v| v.is_finite())?;
                        Some((m, a))
                    });
                    let Some((m, a)) = pair else {
                        return Err(format!(
                            "'machAlt' row {i} should be [mach, altitude] numbers"
                        ));
                    };
                    machs.push(m);
                    altitudes.push(a);
                }
                table = Some((machs, altitudes));
            }
        }
        Some(_) => {
            return Err("'machAlt' should be a list of [mach, altitude] rows".into());
        }
    }
    let mut points = Vec::with_capacity(n as usize);
    for i in 0..n {
        let mach = mach_min + i as f64 * mach_step;
        let mut point = SweepPoint {
            mach,
            ..SweepPoint::default()
        };
        if let Some((ma_mach, ma_alt)) = &table {
            let last = ma_mach.len() - 1;
            let altitude = if mach <= ma_mach[0] {
                ma_alt[0]
            } else if mach >= ma_mach[last] {
                ma_alt[last]
            } else {
                let mut j = 1;
                while ma_mach[j] < mach {
                    j += 1;
                }
                let s = (mach - ma_mach[j - 1]) / (ma_mach[j] - ma_mach[j - 1]);
                ma_alt[j - 1] + s * (ma_alt[j] - ma_alt[j - 1])
            };
            point.altitude = altitude;
            point.has_altitude = 1;
        }
        points.push(point);
    }
    Ok(points)
}

/// The facade's angle checks: degrees in, finite and within the magnitude limit.
pub fn finite_arg(what: &str, v: f64) -> Result<f64, String> {
    if !v.is_finite() || v.abs() > MAX_MAGNITUDE {
        return Err(format!(
            "{what} must be a finite number within +/-1000000.0 (got {})",
            java_double(v)
        ));
    }
    Ok(v)
}

/// OpenRocketEngine.getAeroSweep. Parts are keyed by the host's node ids, as componentMasses keys them.
pub fn aero_sweep(
    t: &mut Tree,
    ref_length: f64,
    models: &[&str],
    options: &Value,
) -> Result<AeroSweep, String> {
    let aoa = to_radians(json_double(options, "aoaDeg", 0.0));
    let theta = to_radians(json_double(options, "thetaDeg", 0.0));
    let roll_rate = json_double(options, "rollRate", 0.0);
    let points = sweep_points(options)?;
    let first_mach = points.first().map_or(0.0, |p| p.mach);
    let CompiledAero {
        model,
        parts,
        has_nozzle,
        ..
    } = compile_aero(t, ref_length, models, first_mach)?;
    let m = crate::read_model(&model)
        .map_err(|status| format!("astra kernel refused the sweep (status {status})"))?;
    let (totals, rows) = sweep(
        &m,
        &points,
        SweepAngles {
            aoa,
            theta,
            roll_rate,
        },
    );

    let n = points.len();
    let mut non_finite = 0;
    let mut count = |vs: &[f64]| non_finite += vs.iter().filter(|v| !v.is_finite()).count();
    let part_count = parts.len();
    let mut components = Vec::new();
    for (index, p) in parts.iter().enumerate() {
        if !p.aerodynamic {
            continue;
        }
        let c = p.component;
        // Each series starts at 0 and adds the point's value, as the facade's do.
        let zeros = || vec![0.0; n];
        let (mut cd, mut cd_instance, mut friction, mut pressure, mut base) =
            (zeros(), zeros(), zeros(), zeros(), zeros());
        let (mut roll_force, mut roll_damp, mut cna, mut cp_moment) =
            (zeros(), zeros(), zeros(), zeros());
        for i in 0..n {
            let f = &rows[i * part_count + index];
            count(&[
                f.cd_total,
                f.cd,
                f.friction,
                f.pressure,
                f.base,
                f.roll_force,
                f.roll_damp,
            ]);
            count(&[f.cna, f.cp]);
            cd[i] += f.cd_total;
            cd_instance[i] += f.cd;
            friction[i] += f.friction;
            pressure[i] += f.pressure;
            base[i] += f.base;
            roll_force[i] += f.roll_force;
            roll_damp[i] += f.roll_damp;
            cna[i] += f.cna;
            cp_moment[i] += f.cp * f.cna;
        }
        let cp: Vec<f64> = cna
            .iter()
            .zip(&cp_moment)
            .map(|(&w, &m)| if w != 0.0 { m / w } else { 0.0 })
            .collect();
        components.push(SweepComponent {
            key: t.nodes[c]
                .app_id
                .clone()
                .unwrap_or_else(|| format!("#{index}")),
            name: t.nodes[c].b.name.clone(),
            cd: cells(&cd),
            cd_instance: cells(&cd_instance),
            instances: t.instance_count(c),
            type_name: type_name(t, c),
            friction: cells(&friction),
            pressure: cells(&pressure),
            base: cells(&base),
            roll_force: cells(&roll_force),
            roll_damp: cells(&roll_damp),
            cna: cells(&cna),
            cp: cells(&cp),
        });
    }
    let series = |f: fn(&crate::layout::SweepPointResult) -> f64| -> Vec<Option<f64>> {
        totals.iter().map(|x| cell(f(x))).collect()
    };
    Ok(AeroSweep {
        machs: points.iter().map(|p| cell(p.mach)).collect(),
        has_nozzle,
        non_finite,
        cp: series(|x| x.cp),
        cna: series(|x| x.cna),
        power_off: DragSeries {
            total: series(|x| x.off_total),
            friction: series(|x| x.off_friction),
            pressure: series(|x| x.off_pressure),
            base: series(|x| x.off_base),
        },
        power_on: DragSeries {
            total: series(|x| x.on_total),
            friction: series(|x| x.on_friction),
            pressure: series(|x| x.on_pressure),
            base: series(|x| x.on_base),
        },
        components,
    })
}
