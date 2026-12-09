//! A batch's answer: the kernel's rows (sim::batch) shaped as the contract's BatchSummary, as batchBySimulating shapes
//! a summary flight's (web/src/engine/batch.ts): a figure the flight did not reach is null, and a sample that failed
//! reports the message its single flight gives. The batch's expressions fly in every sample's options, each reduced by
//! the kernel (REDUCE_*) as reduceExpressions reduces a flight's series.
use crate::front::expressions::formula::java_trim;
use crate::front::sim::result::failure_message;
use crate::layout::{
    BATCH_DEPLOYMENT_VELOCITY, BATCH_FLIGHT_TIME, BATCH_GROUND_HIT_VELOCITY,
    BATCH_LAUNCH_ROD_VELOCITY, BATCH_MAX_ACCELERATION, BATCH_MAX_ALTITUDE, BATCH_MAX_MACH,
    BATCH_MAX_VELOCITY, BATCH_OPTIMUM_DELAY, BATCH_TIME_TO_APOGEE, BatchResultRow, MassBody,
    REDUCE_APOGEE, REDUCE_BURNOUT, REDUCE_DEPLOYMENT, REDUCE_FINAL, REDUCE_MAX, REDUCE_MIN,
    REDUCE_SEPARATION, STATUS_FLIGHT_FAILED, STATUS_OK,
};
use serde_json::{Map, Value};

/// A contract ExpressionReduction's REDUCE_* code.
pub fn reduction_code(reduction: &str) -> Option<u32> {
    Some(match reduction {
        "max" => REDUCE_MAX,
        "min" => REDUCE_MIN,
        "final" => REDUCE_FINAL,
        "apogee" => REDUCE_APOGEE,
        "atBurnout" => REDUCE_BURNOUT,
        "atDeployment" => REDUCE_DEPLOYMENT,
        "atSeparation" => REDUCE_SEPARATION,
        _ => return None,
    })
}

/// A metric's figure read from a BatchResultRow.
pub type Figure = fn(&BatchResultRow) -> f64;

/// A contract BatchMetric's bit in BatchHeader.metrics and its figure in BatchResultRow.
pub fn metric(name: &str) -> Option<(u32, Figure)> {
    Some(match name {
        "maxAltitude" => (BATCH_MAX_ALTITUDE, |r| r.max_altitude),
        "maxVelocity" => (BATCH_MAX_VELOCITY, |r| r.max_velocity),
        "maxAcceleration" => (BATCH_MAX_ACCELERATION, |r| r.max_acceleration),
        "maxMachNumber" => (BATCH_MAX_MACH, |r| r.max_mach),
        "timeToApogee" => (BATCH_TIME_TO_APOGEE, |r| r.time_to_apogee),
        "flightTime" => (BATCH_FLIGHT_TIME, |r| r.flight_time),
        "groundHitVelocity" => (BATCH_GROUND_HIT_VELOCITY, |r| r.ground_hit_velocity),
        "launchRodVelocity" => (BATCH_LAUNCH_ROD_VELOCITY, |r| r.launch_rod_velocity),
        "deploymentVelocity" => (BATCH_DEPLOYMENT_VELOCITY, |r| r.deployment_velocity),
        "optimumDelay" => (BATCH_OPTIMUM_DELAY, |r| r.optimum_delay),
        _ => return None,
    })
}

/// The batch's expressions as the kernel reduces them: each flown one's REDUCE_* code in the program's order (the
/// symbols `flown` lists), and for each requested expression its figure's place among them (None for one that does
/// not fly: a fault, or a repeated symbol, which only its first use can have). `reductions` is each requested
/// expression's REDUCE_* code, in request order.
pub fn batch_reductions(
    symbols: &[&str],
    reductions: &[u32],
    flown: &[String],
) -> (Vec<u32>, Vec<Option<usize>>) {
    let symbols: Vec<&str> = symbols.iter().map(|s| java_trim(s)).collect();
    let first = |s: &str| symbols.iter().position(|&t| t == s);
    let places = symbols
        .iter()
        .enumerate()
        .map(|(i, &s)| {
            if first(s) == Some(i) {
                flown.iter().position(|f| f == s)
            } else {
                None
            }
        })
        .collect();
    let codes = flown
        .iter()
        .filter_map(|f| first(f).map(|i| reductions[i]))
        .collect();
    (codes, places)
}

fn finite(v: f64) -> Value {
    if v.is_finite() {
        Value::from(v)
    } else {
        Value::Null
    }
}

/// One sample's answer as batchBySimulating gives it: the asked figures (null where not finite), or the error, and
/// when the batch has expressions, each requested one's figure from `figures` (the kernel's, in the program's order)
/// by its place among them. `structures` is the sample's model's stage set structures, for the error.
pub fn batch_summary(
    row: &BatchResultRow,
    metrics: &[&str],
    figures: &[f64],
    places: Option<&[Option<usize>]>,
    structures: &[Option<MassBody>],
) -> Value {
    let error = |message: String| {
        let mut m = Map::new();
        m.insert("error".into(), Value::String(message));
        Value::Object(m)
    };
    if row.status == STATUS_FLIGHT_FAILED {
        return error(failure_message(
            row.failure,
            [row.failure_x, row.failure_y, row.failure_z, row.failure_w],
            structures,
        ));
    }
    if row.status != STATUS_OK {
        return error(format!(
            "astra kernel refused the flight (status {})",
            row.status
        ));
    }
    let mut summary = Map::new();
    for &name in metrics {
        let v = metric(name).map_or(f64::NAN, |(_, figure)| figure(row));
        summary.insert(name.to_string(), finite(v));
    }
    let mut out = Map::new();
    out.insert("figures".into(), Value::Object(summary));
    if let Some(places) = places {
        let expressions = places
            .iter()
            .map(|p| {
                p.and_then(|k| figures.get(k).copied())
                    .map_or(Value::Null, finite)
            })
            .collect();
        out.insert("expressions".into(), Value::Array(expressions));
    }
    Value::Object(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reductions_follow_the_program_and_drop_repeats() {
        let flown = vec!["b".to_string(), "a".to_string()];
        let (codes, places) = batch_reductions(
            &[" a", "b", "a", "c"],
            &[REDUCE_MAX, REDUCE_MIN, REDUCE_FINAL, REDUCE_APOGEE],
            &flown,
        );
        assert_eq!(codes, vec![REDUCE_MIN, REDUCE_MAX]);
        assert_eq!(places, vec![Some(1), Some(0), None, None]);
    }

    #[test]
    fn a_summary_nulls_what_is_not_finite() {
        let row = BatchResultRow {
            status: STATUS_OK,
            max_altitude: 120.5,
            max_velocity: f64::NAN,
            ..BatchResultRow::default()
        };
        let got = batch_summary(
            &row,
            &["maxAltitude", "maxVelocity"],
            &[3.0, f64::INFINITY],
            Some(&[Some(0), Some(1), None]),
            &[],
        );
        assert_eq!(
            got,
            serde_json::json!({
                "figures": {"maxAltitude": 120.5, "maxVelocity": null},
                "expressions": [3.0, null, null],
            })
        );
        let refused = BatchResultRow { status: 3, ..row };
        assert_eq!(
            batch_summary(&refused, &[], &[], None, &[])["error"],
            "astra kernel refused the flight (status 3)"
        );
    }
}
