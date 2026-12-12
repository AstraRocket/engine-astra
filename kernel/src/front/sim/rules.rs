//! astra's own flight rules written for the kernel (crate::sim::flight's rules): desktop's AirStart and StopSimulation
//! extensions as FlightOptions fields, the event rules as FlightRule rows, and desktop's RollControl. The OpenRocket
//! backends never fly any of them, so engine-java has no answer to hold them to.
use crate::layout::{
    EVENT_APOGEE, EVENT_BURNOUT, EVENT_LAUNCHROD, EVENT_RECOVERY_DEVICE_DEPLOYMENT,
    EVENT_STAGE_SEPARATION, FlightRule, RULE_ABOVE, RULE_ALTITUDE, RULE_BELOW, RULE_DEPLOY,
    RULE_IGNITE, RULE_SPEED, RULE_STOP,
};
use serde_json::Value;

/// The kernel's numbers for what a rule names: a stage by its node id (its place among the rocket's stages), a recovery
/// device by its node id (its place among the launch configuration's active devices), and the launch stage's id.
#[derive(Clone, Debug, Default)]
pub struct RuleTargets {
    pub stages: Vec<Option<String>>,
    pub devices: Vec<Option<String>>,
    pub launch_stage: Option<String>,
}

impl RuleTargets {
    fn stage(&self, id: &str) -> Option<u32> {
        self.stages
            .iter()
            .position(|s| s.as_deref() == Some(id))
            .map(|i| i as u32)
    }

    fn device(&self, id: &str) -> Option<u32> {
        self.devices
            .iter()
            .position(|s| s.as_deref() == Some(id))
            .map(|i| i as u32)
    }

    fn is_launch_stage(&self, id: &str) -> bool {
        self.launch_stage.as_deref() == Some(id)
    }
}

fn finite(v: Option<&Value>) -> Option<f64> {
    v.and_then(Value::as_f64).filter(|x| x.is_finite())
}

/// AirStart's fields, checked: a finite altitude and speed.
pub struct AirStart {
    pub air_start: u32,
    pub altitude: f64,
    pub velocity: f64,
}

pub fn air_start_fields(a: Option<&Value>) -> Result<AirStart, String> {
    let Some(a) = a else {
        return Ok(AirStart {
            air_start: 0,
            altitude: 0.0,
            velocity: 0.0,
        });
    };
    match (finite(a.get("altitude")), finite(a.get("velocity"))) {
        (Some(altitude), Some(velocity)) => Ok(AirStart {
            air_start: 1,
            altitude,
            velocity,
        }),
        _ => Err("An air start needs a finite altitude and speed".to_string()),
    }
}

/// StopSimulation's fields, checked; its time a whole number of seconds, as desktop's config.getInt reads it.
pub struct Stop {
    pub stop: u32,
    pub time: f64,
    pub step: u32,
}

pub fn stop_fields(s: Option<&Value>) -> Result<Stop, String> {
    let Some(s) = s else {
        return Ok(Stop {
            stop: 0,
            time: 0.0,
            step: 0,
        });
    };
    match (finite(s.get("time")), finite(s.get("step"))) {
        (Some(time), Some(step)) if (0.0..=4294967295.0).contains(&step) => Ok(Stop {
            stop: 1,
            time: time.trunc(),
            step: step.trunc() as u32,
        }),
        _ => Err("A stop simulation needs a finite time and a step count of 0 or more".to_string()),
    }
}

fn rule_event(name: Option<&str>) -> Option<u32> {
    Some(match name? {
        "LAUNCHROD" => EVENT_LAUNCHROD,
        "BURNOUT" => EVENT_BURNOUT,
        "STAGE_SEPARATION" => EVENT_STAGE_SEPARATION,
        "APOGEE" => EVENT_APOGEE,
        "RECOVERY_DEVICE_DEPLOYMENT" => EVENT_RECOVERY_DEVICE_DEPLOYMENT,
        _ => return None,
    })
}

/// JavaScript's String() of a JSON value, for a message.
fn js_string(v: Option<&Value>) -> String {
    match v {
        None => "undefined".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(other) => other.to_string(),
    }
}

/// The rules as FlightRule rows, each target resolved; a rule naming a part the flight does not have is refused.
pub fn rule_rows(rules: Option<&Value>, targets: &RuleTargets) -> Result<Vec<FlightRule>, String> {
    let Some(rules) = rules.and_then(Value::as_array) else {
        return Ok(Vec::new());
    };
    let mut out = Vec::new();
    for (i, r) in rules.iter().enumerate() {
        let which = format!("flight rule {}", i + 1);
        let action = r.get("action").and_then(Value::as_str);
        if action == Some("stop") {
            let event = rule_event(r.get("event").and_then(Value::as_str)).ok_or_else(|| {
                format!(
                    "{which} stops at an unknown event: {}",
                    js_string(r.get("event"))
                )
            })?;
            out.push(FlightRule {
                action: RULE_STOP,
                event,
                ..FlightRule::default()
            });
            continue;
        }
        let when = r.get("when");
        let quantity = match when.and_then(|w| w.get("quantity")).and_then(Value::as_str) {
            Some("altitude") => Some(RULE_ALTITUDE),
            Some("speed") => Some(RULE_SPEED),
            _ => None,
        };
        let comparison = match when
            .and_then(|w| w.get("comparison"))
            .and_then(Value::as_str)
        {
            Some("above") => Some(RULE_ABOVE),
            Some("below") => Some(RULE_BELOW),
            _ => None,
        };
        let value = finite(when.and_then(|w| w.get("value")));
        let (Some(quantity), Some(comparison), Some(value)) = (quantity, comparison, value) else {
            return Err(format!(
                "{which} needs an altitude or speed, above or below a finite value"
            ));
        };
        let delay = match r.get("delay") {
            None | Some(Value::Null) => Some(0.0),
            Some(d) => d.as_f64().filter(|d| d.is_finite() && *d >= 0.0),
        };
        let Some(delay) = delay else {
            return Err(format!("{which} needs a delay of 0 s or more"));
        };
        let ignite = action == Some("ignite");
        let stage_id = r.get("stageId").and_then(Value::as_str).unwrap_or("");
        // A rule acts only once the rocket has left its launch guide, which takes a lit motor: the launch stage's own
        // ignition, which the rule would replace.
        if ignite && targets.is_launch_stage(stage_id) {
            return Err(format!(
                "{which} lights the stage the rocket lifts off on; a rule can light only a stage above it"
            ));
        }
        let target = if ignite {
            targets.stage(stage_id)
        } else {
            targets.device(r.get("deviceId").and_then(Value::as_str).unwrap_or(""))
        };
        let Some(target) = target else {
            return Err(if ignite {
                format!("{which} lights a stage this flight does not have")
            } else {
                format!("{which} deploys a recovery device this flight does not have")
            });
        };
        out.push(FlightRule {
            action: if ignite { RULE_IGNITE } else { RULE_DEPLOY },
            event: 0,
            target,
            quantity,
            comparison,
            reserved: 0,
            value,
            delay,
        });
    }
    Ok(out)
}

/// RollControl's fields, checked: finite figures, as desktop's getDouble reads them.
#[derive(Default)]
pub struct Roll {
    pub roll: u32,
    pub start_time: f64,
    pub set_point: f64,
    pub fin_rate: f64,
    pub max_fin_angle: f64,
    pub kp: f64,
    pub ki: f64,
}

pub fn roll_fields(r: Option<&Value>) -> Result<Roll, String> {
    let Some(r) = r else {
        return Ok(Roll::default());
    };
    let figure = |k: &str| finite(r.get(k));
    let figures = [
        "startTime",
        "setPoint",
        "finRate",
        "maxFinAngle",
        "kp",
        "ki",
    ]
    .map(figure);
    let [
        Some(start_time),
        Some(set_point),
        Some(fin_rate),
        Some(max_fin_angle),
        Some(kp),
        Some(ki),
    ] = figures
    else {
        return Err("Roll control needs finite figures".to_string());
    };
    Ok(Roll {
        roll: 1,
        start_time,
        set_point,
        fin_rate,
        max_fin_angle,
        kp,
        ki,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// Three stages (the booster, at index 2, lifts off) and two devices.
    fn targets() -> RuleTargets {
        RuleTargets {
            stages: vec![
                Some("sustainer".into()),
                Some("middle".into()),
                Some("booster".into()),
            ],
            devices: vec![Some("drogue".into()), Some("main".into())],
            launch_stage: Some("booster".into()),
        }
    }

    fn refusal(rules: Value) -> String {
        rule_rows(Some(&rules), &targets()).expect_err("a refusal")
    }

    #[test]
    fn no_extension_asked_for_flies_none() {
        assert_eq!(air_start_fields(None).unwrap().air_start, 0);
        assert_eq!(stop_fields(None).unwrap().stop, 0);
        assert_eq!(roll_fields(None).unwrap().roll, 0);
        assert!(rule_rows(None, &targets()).unwrap().is_empty());
    }

    #[test]
    fn an_air_start_takes_its_altitude_and_speed_and_refuses_a_missing_one() {
        let a = air_start_fields(Some(&json!({"altitude": 120.5, "velocity": 30.0}))).unwrap();
        assert_eq!((a.air_start, a.altitude, a.velocity), (1, 120.5, 30.0));
        assert_eq!(
            air_start_fields(Some(&json!({"altitude": 120.5})))
                .err()
                .unwrap(),
            "An air start needs a finite altitude and speed"
        );
    }

    #[test]
    fn a_stop_reads_whole_seconds_and_refuses_a_negative_step_count() {
        // StopSimulation reads its time with config.getInt.
        let s = stop_fields(Some(&json!({"time": 12.9, "step": 40.7}))).unwrap();
        assert_eq!((s.stop, s.time, s.step), (1, 12.0, 40));
        assert_eq!(
            stop_fields(Some(&json!({"time": 12.0, "step": -1.0})))
                .err()
                .unwrap(),
            "A stop simulation needs a finite time and a step count of 0 or more"
        );
    }

    #[test]
    fn roll_control_takes_its_six_figures_and_refuses_a_missing_one() {
        let figures = json!({"startTime": 0.5, "setPoint": 1.0, "finRate": 2.0, "maxFinAngle": 0.2, "kp": 0.3, "ki": 0.4});
        let r = roll_fields(Some(&figures)).unwrap();
        assert_eq!(
            (
                r.roll,
                r.start_time,
                r.set_point,
                r.fin_rate,
                r.max_fin_angle,
                r.kp,
                r.ki
            ),
            (1, 0.5, 1.0, 2.0, 0.2, 0.3, 0.4)
        );
        let mut short = figures.clone();
        short.as_object_mut().unwrap().remove("ki");
        assert_eq!(
            roll_fields(Some(&short)).err().unwrap(),
            "Roll control needs finite figures"
        );
    }

    #[test]
    fn each_rule_resolves_its_stage_or_device_to_its_place() {
        let rows = rule_rows(
            Some(&json!([
                {"action": "stop", "event": "APOGEE"},
                {"action": "ignite", "stageId": "middle", "when": {"quantity": "altitude", "comparison": "above", "value": 300.0}, "delay": 1.5},
                {"action": "deploy", "deviceId": "main", "when": {"quantity": "speed", "comparison": "below", "value": 20.0}},
            ])),
            &targets(),
        )
        .unwrap();
        assert_eq!((rows[0].action, rows[0].event), (RULE_STOP, EVENT_APOGEE));
        let r = &rows[1];
        assert_eq!(
            (
                r.action,
                r.target,
                r.quantity,
                r.comparison,
                r.value,
                r.delay
            ),
            (RULE_IGNITE, 1, RULE_ALTITUDE, RULE_ABOVE, 300.0, 1.5)
        );
        let r = &rows[2];
        assert_eq!(
            (
                r.action,
                r.target,
                r.quantity,
                r.comparison,
                r.value,
                r.delay
            ),
            (RULE_DEPLOY, 1, RULE_SPEED, RULE_BELOW, 20.0, 0.0)
        );
    }

    #[test]
    fn each_faulty_rule_is_refused_by_its_place() {
        let when = json!({"quantity": "altitude", "comparison": "above", "value": 1.0});
        assert_eq!(
            refusal(json!([{"action": "stop", "event": "LAUNCH"}])),
            "flight rule 1 stops at an unknown event: LAUNCH"
        );
        assert_eq!(
            refusal(json!([{"action": "stop", "event": "APOGEE"}, {"action": "stop"}])),
            "flight rule 2 stops at an unknown event: undefined"
        );
        assert_eq!(
            refusal(
                json!([{"action": "deploy", "deviceId": "main", "when": {"quantity": "mach", "comparison": "above", "value": 1.0}}])
            ),
            "flight rule 1 needs an altitude or speed, above or below a finite value"
        );
        assert_eq!(
            refusal(json!([{"action": "deploy", "deviceId": "main", "when": when, "delay": -0.5}])),
            "flight rule 1 needs a delay of 0 s or more"
        );
        assert_eq!(
            refusal(json!([{"action": "ignite", "stageId": "booster", "when": when}])),
            "flight rule 1 lights the stage the rocket lifts off on; a rule can light only a stage above it"
        );
        assert_eq!(
            refusal(json!([{"action": "ignite", "stageId": "pod", "when": when}])),
            "flight rule 1 lights a stage this flight does not have"
        );
        assert_eq!(
            refusal(json!([{"action": "deploy", "deviceId": "streamer", "when": when}])),
            "flight rule 1 deploys a recovery device this flight does not have"
        );
    }
}
