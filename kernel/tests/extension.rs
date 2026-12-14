//! A flight extended by the host's extension (sim/extension.rs, front/sim/extend.rs): an extension that changes
//! nothing leaves every .ork design's flight as it was but for what an extended flight gives up (the optimum delay's
//! coast flight and the rail exit probe), and what each hook writes back flows into the flight.
use astra_kernel::api::{Answer, decode, design_call, design_free, design_new};
use astra_kernel::front::sim::extend::{NativeHost, set_native_host};
use astra_kernel::sim::extension::{
    ACTION_DEPLOY, ACTION_END, ACTION_IGNITE, ACTION_SEPARATE, EXTEND_AERO, EXTEND_MASS,
    EXTEND_POST_STEP, EXTEND_PRE_STEP, EXTEND_THRUST, EXTEND_WIND, POINT, aero, mass, step, thrust,
    wind,
};
use serde_json::{Value, json};
use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;

fn case(name: &str) -> Value {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/designs/cases")
        .join(name);
    serde_json::from_str(&std::fs::read_to_string(path).expect("a case")).expect("case JSON")
}

fn cases() -> Vec<(String, Value)> {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/designs/cases");
    let mut names: Vec<String> = std::fs::read_dir(&dir)
        .expect("cases")
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter(|n| n.starts_with("ork_"))
        .collect();
    names.sort();
    assert!(!names.is_empty(), "no .ork designs in tests/designs/cases");
    names.into_iter().map(|n| (n.clone(), case(&n))).collect()
}

/// The case's design, set up with its calls.
fn design(case: &Value) -> u32 {
    let unit = case["input"]["lengthUnit"].as_str().unwrap_or("cm");
    let h = design_new(&decode(&case["input"]["tree"]), unit).expect("a design");
    for call in case["calls"].as_array().map_or(&[][..], Vec::as_slice) {
        let call = call.as_array().expect("a call");
        design_call(h, call[0].as_str().expect("a name"), &call[1..]).expect("a setter");
    }
    h
}

const ALL: &str = "all";

fn hooks(names: &[&str]) -> Value {
    let every = [
        "start", "end", "preStep", "postStep", "event", "wind", "thrust", "mass", "aero",
    ];
    let on: Vec<&str> = if names == [ALL] {
        every.to_vec()
    } else {
        names.to_vec()
    };
    Value::Object(on.iter().map(|k| (k.to_string(), json!(true))).collect())
}

/// What the host was called with, for a test to read after the flight.
#[derive(Default)]
struct Log {
    messages: Vec<Value>,
    /// Calls by hook bit.
    calls: std::collections::BTreeMap<u32, usize>,
}

type MessageFn = Box<dyn FnMut(&Value, &mut [f64]) -> i32>;
type HookFn = Box<dyn FnMut(u32, &mut [f64]) -> i32>;

/// A native host: each call logged, then answered by the test's functions.
struct Host {
    log: Rc<RefCell<Log>>,
    message: MessageFn,
    hook: HookFn,
}

impl NativeHost for Host {
    fn message(&mut self, json: &Value, values: &mut [f64]) -> i32 {
        self.log.borrow_mut().messages.push(json.clone());
        (self.message)(json, values)
    }

    fn hook(&mut self, hook: u32, _branch: u32, values: &mut [f64]) -> i32 {
        *self.log.borrow_mut().calls.entry(hook).or_default() += 1;
        (self.hook)(hook, values)
    }
}

/// Flies `options` extended at `on` with the host's answers: the answer and what the host was called with.
fn extended(
    h: u32,
    method: &str,
    options: &Value,
    on: &[&str],
    message: MessageFn,
    hook: HookFn,
) -> (Result<Answer, String>, Log) {
    let log = Rc::new(RefCell::new(Log::default()));
    set_native_host(Some(Box::new(Host {
        log: log.clone(),
        message,
        hook,
    })));
    let a = design_call(h, method, &[options.clone(), Value::Null, hooks(on)]);
    set_native_host(None);
    let log = Rc::try_unwrap(log)
        .ok()
        .expect("the host is gone")
        .into_inner();
    (a, log)
}

fn go_message() -> MessageFn {
    Box::new(|_, _| 0)
}

fn go_hook() -> HookFn {
    Box::new(|_, _| 0)
}

fn bits(a: &Answer) -> Vec<u64> {
    a.floats.iter().map(|v| v.to_bits()).collect()
}

/// The answer's JSON without what an extended flight gives up or adds.
fn comparable(a: &Answer) -> Value {
    let mut j = a.json.clone();
    if let Some(o) = j.as_object_mut() {
        o.remove("extended");
        if let Some(s) = o.get_mut("summary").and_then(Value::as_object_mut) {
            s.remove("optimumDelay");
            s.remove("railLengthNeeded");
        }
    }
    j
}

fn column(a: &Answer, series: &Value, key: &str) -> Vec<f64> {
    let c = series[key]["$f64"].as_array().expect("a column");
    let (start, len) = (
        c[0].as_u64().unwrap() as usize,
        c[1].as_u64().unwrap() as usize,
    );
    a.floats[start..start + len].to_vec()
}

fn summary(a: &Answer, key: &str) -> f64 {
    a.json["summary"][key].as_f64().unwrap_or(f64::NAN)
}

fn event_times(a: &Answer, kind: &str) -> Vec<f64> {
    a.json["events"]
        .as_array()
        .expect("events")
        .iter()
        .filter(|e| e["type"] == kind)
        .map(|e| e["time"].as_f64().unwrap())
        .collect()
}

#[test]
fn an_extension_that_changes_nothing_leaves_every_flight_as_it_was() {
    let mut flights = 0;
    let mut calls = std::collections::BTreeMap::<u32, usize>::new();
    let mut gave_up = 0;
    for (name, case) in cases() {
        let h = design(&case);
        for options in case["flights"].as_array().map_or(&[][..], Vec::as_slice) {
            let plain = design_call(h, "flight", std::slice::from_ref(options));
            let (ext, log) = extended(h, "flight", options, &[ALL], go_message(), go_hook());
            let (plain, ext) = match (plain, ext) {
                (Ok(p), Ok(e)) => (p, e),
                (Err(p), Err(e)) => {
                    assert_eq!(p, e, "{name}");
                    continue;
                }
                // The coast flight failing fails the flight; an extended flight flies none.
                (Err(p), Ok(_)) if p.contains("coast to apogee") => continue,
                (p, e) => panic!("{name}: {:?} plain, {:?} extended", p.err(), e.err()),
            };
            assert_eq!(ext.json["extended"], json!(true), "{name}");
            assert_eq!(plain.json.get("extended"), None, "{name}");
            assert_eq!(comparable(&plain), comparable(&ext), "{name}");
            assert_eq!(bits(&plain), bits(&ext), "{name}: the columns");
            // The optimum delay is the flight's own or, where it needed the coast flight, NaN.
            let (p, e) = (
                &plain.json["summary"]["optimumDelay"],
                &ext.json["summary"]["optimumDelay"],
            );
            if p != e {
                assert!(e.is_null(), "{name}: optimum delay {p} became {e}");
                gave_up += 1;
            }
            if plain.json["summary"].get("railLengthNeeded").is_some() {
                assert!(ext.json["summary"]["railLengthNeeded"].is_null(), "{name}");
            }
            let kinds: Vec<&str> = log
                .messages
                .iter()
                .filter_map(|m| m["message"].as_str())
                .collect();
            assert_eq!(kinds.first(), Some(&"start"), "{name}");
            assert_eq!(kinds.last(), Some(&"end"), "{name}");
            assert_eq!(kinds.iter().filter(|&&k| k == "start").count(), 1, "{name}");
            assert!(
                kinds.contains(&"event"),
                "{name}: no event reached the extension"
            );
            for (k, n) in log.calls {
                *calls.entry(k).or_default() += n;
            }
            flights += 1;
        }
        design_free(h);
    }
    assert!(flights > 50, "{flights} flights");
    assert!(gave_up > 0, "no flight needed the coast flight");
    for hook in [
        EXTEND_PRE_STEP,
        EXTEND_POST_STEP,
        EXTEND_WIND,
        EXTEND_THRUST,
        EXTEND_MASS,
        EXTEND_AERO,
    ] {
        assert!(calls.get(&hook).copied().unwrap_or(0) > 1000, "hook {hook}");
    }
}

const SIMPLE: &str = "ork_public_examples_a-simple-model-rocket_ork__0.json";

/// The simple model rocket and its first flight's options.
fn simple() -> (u32, Value) {
    let c = case(SIMPLE);
    (design(&c), c["flights"][0].clone())
}

/// The simple model rocket flown with one evaluation hook answered by `change`.
fn with_hook(on: &str, change: impl FnMut(u32, &mut [f64]) -> i32 + 'static) -> Answer {
    let (h, options) = simple();
    let (a, _) = extended(h, "flight", &options, &[on], go_message(), Box::new(change));
    design_free(h);
    a.expect("a flight")
}

fn plain_simple() -> Answer {
    let (h, options) = simple();
    let a = design_call(h, "flight", &[options]).expect("a flight");
    design_free(h);
    a
}

#[test]
fn the_thrust_mass_and_aero_hooks_change_the_flight() {
    let plain = summary(&plain_simple(), "maxAltitude");
    let more_thrust = with_hook("thrust", |_, v| {
        v[thrust::THRUST] *= 1.5;
        0
    });
    assert!(summary(&more_thrust, "maxAltitude") > plain * 1.2);
    let heavier = with_hook("mass", |_, v| {
        v[mass::MASS] *= 1.5;
        v[mass::IYY] *= 1.5;
        v[mass::IXX] *= 1.5;
        0
    });
    assert!(summary(&heavier, "maxAltitude") < plain * 0.9);
    let draggier = with_hook("aero", |_, v| {
        v[aero::CD] *= 3.0;
        0
    });
    assert!(summary(&draggier, "maxAltitude") < plain * 0.9);
    // The stored drag coefficient is the hook's.
    let cd = column(&draggier, &draggier.json["series"], "Cd");
    let p = plain_simple();
    let plain_cd = column(&p, &p.json["series"], "Cd");
    assert!(
        (cd[20] / plain_cd[20] - 3.0).abs() < 0.2,
        "{} {}",
        cd[20],
        plain_cd[20]
    );
    let no_thrust = with_hook("thrust", |_, v| {
        v[thrust::THRUST] = 0.0;
        0
    });
    assert!(summary(&no_thrust, "maxAltitude") < 1.0);
}

#[test]
fn the_wind_hook_blows_the_rocket_downwind() {
    let east = |a: &Answer| *column(a, &a.json["series"], "Px").last().unwrap();
    let plain = east(&plain_simple());
    let blown = with_hook("wind", |_, v| {
        v[wind::WIND] = 10.0;
        v[wind::WIND + 1] = 0.0;
        v[wind::WIND + 2] = 0.0;
        0
    });
    assert!(
        (east(&blown) - plain).abs() > 50.0,
        "{} vs {}",
        east(&blown),
        plain
    );
}

#[test]
fn a_step_hook_changes_the_state_and_queues_actions() {
    let (h, options) = simple();
    let plain = design_call(h, "flight", std::slice::from_ref(&options)).expect("a flight");
    // A push upward once, past the launch guide.
    let mut pushed = false;
    let (a, log) = extended(
        h,
        "flight",
        &options,
        &["postStep"],
        go_message(),
        Box::new(move |hook, v| {
            assert_eq!(hook, EXTEND_POST_STEP);
            assert_eq!(v[step::ACTION_COUNT], 0.0);
            if !pushed && v[step::FLAGS] as u32 & 2 != 0 {
                v[6] += 20.0;
                pushed = true;
            }
            0
        }),
    );
    let a = a.expect("a flight");
    assert!(summary(&a, "maxAltitude") > summary(&plain, "maxAltitude") + 10.0);
    assert!(log.calls[&EXTEND_POST_STEP] > 100);
    // An end at one second.
    let (a, _) = extended(
        h,
        "flight",
        &options,
        &["preStep"],
        go_message(),
        Box::new(|_, v| {
            if v[0] >= 1.0 {
                v[step::ACTION_COUNT] = 1.0;
                v[step::ACTIONS] = f64::from(ACTION_END);
            }
            0
        }),
    );
    let a = a.expect("a flight");
    let ends = event_times(&a, "SIMULATION_END");
    assert!(ends.len() == 1 && (1.0..1.1).contains(&ends[0]), "{ends:?}");
    design_free(h);
}

#[test]
fn an_event_can_be_skipped_and_a_device_deployed_by_an_action() {
    // The simple model rocket burns out at 0.534 s and deploys its chute at 3.5355 s, after apogee at 3.37 s.
    let (h, options) = simple();
    let plain = design_call(h, "flight", std::slice::from_ref(&options)).expect("a flight");
    assert_eq!(event_times(&plain, "RECOVERY_DEVICE_DEPLOYMENT").len(), 1);
    let skip = |m: &Value, _: &mut [f64]| -> i32 {
        i32::from(m["message"] == "event" && m["type"] == "RECOVERY_DEVICE_DEPLOYMENT")
    };
    let (a, _) = extended(h, "flight", &options, &["event"], Box::new(skip), go_hook());
    let a = a.expect("a flight");
    assert!(event_times(&a, "RECOVERY_DEVICE_DEPLOYMENT").is_empty());
    assert!(summary(&a, "groundHitVelocity") > summary(&plain, "groundHitVelocity") * 2.0);
    // The chute deployed at two seconds by the post step hook, by the device id the start message lists it at; the
    // flight's own deployment after it finds it out already.
    let message = |m: &Value, _: &mut [f64]| -> i32 {
        if m["message"] == "start" {
            assert_eq!(m["devices"].as_array().map(Vec::len), Some(1));
        }
        0
    };
    let mut done = false;
    let hook = move |_: u32, v: &mut [f64]| -> i32 {
        if !done && v[0] >= 2.0 {
            v[step::ACTION_COUNT] = 1.0;
            v[step::ACTIONS] = f64::from(ACTION_DEPLOY);
            v[step::ACTIONS + 1] = 0.0;
            v[step::ACTIONS + 2] = 0.0;
            done = true;
        }
        0
    };
    let (a, _) = extended(
        h,
        "flight",
        &options,
        &["start", "postStep"],
        Box::new(message),
        Box::new(hook),
    );
    let a = a.expect("a flight");
    let deployed = event_times(&a, "RECOVERY_DEVICE_DEPLOYMENT");
    assert!(
        deployed.len() == 1 && (2.0..2.05).contains(&deployed[0]),
        "{deployed:?}"
    );
    assert!(summary(&a, "maxAltitude") < summary(&plain, "maxAltitude"));
    design_free(h);
}

#[test]
fn a_stop_fails_the_flight_and_calls_no_hook_after_it() {
    let (h, options) = simple();
    let mut calls = 0;
    let (a, log) = extended(
        h,
        "flight",
        &options,
        &["end", "postStep", "thrust"],
        go_message(),
        Box::new(move |hook, _| {
            calls += 1;
            if hook == EXTEND_POST_STEP && calls > 50 {
                2
            } else {
                0
            }
        }),
    );
    assert_eq!(
        a.err().as_deref(),
        Some("Simulation failed: an extension stopped the flight")
    );
    let ends: Vec<&Value> = log
        .messages
        .iter()
        .filter(|m| m["message"] == "end")
        .collect();
    assert_eq!(ends.len(), 1);
    assert_eq!(ends[0]["failed"], json!(true));
    // No step after the stop: the stop came at a post step, and the next lap checks it before stepping.
    let steps = log.calls[&EXTEND_POST_STEP];
    let thrusts = log.calls[&EXTEND_THRUST];
    assert!(
        steps < 60 && thrusts < 4 * 60,
        "{steps} steps, {thrusts} thrusts"
    );
    design_free(h);
}

#[test]
fn a_bad_extend_argument_is_refused() {
    let (h, options) = simple();
    for (extend, message) in [
        (json!(3), "extend must be an object or null"),
        (json!({ "steps": true }), "extend has no hook steps"),
        (json!({ "wind": 1 }), "extend.wind must be a boolean"),
    ] {
        let a = design_call(h, "flight", &[options.clone(), Value::Null, extend]);
        assert_eq!(a.err().as_deref(), Some(message));
    }
    // Nothing on is no extension.
    let a = design_call(
        h,
        "flight",
        &[options.clone(), Value::Null, json!({ "wind": false })],
    )
    .expect("a flight");
    assert_eq!(a.json.get("extended"), None);
    design_free(h);
}

#[test]
fn an_extended_batch_starts_each_sample_and_says_it_is_extended() {
    let mut batches = 0;
    for (name, case) in cases() {
        let Some(request) = case.get("batch") else {
            continue;
        };
        let h = design(&case);
        let plain = design_call(h, "batch", std::slice::from_ref(request)).expect("a batch");
        let (ext, log) = extended(h, "batch", request, &[ALL], go_message(), go_hook());
        let ext = ext.expect("a batch");
        let (p, e) = (plain.json.as_array().unwrap(), ext.json.as_array().unwrap());
        assert_eq!(p.len(), e.len());
        let mut flown = Vec::new();
        for (i, (p, e)) in p.iter().zip(e).enumerate() {
            if p.get("error").is_some() {
                continue;
            }
            let mut e = e.clone();
            if e.get("error").is_none() {
                assert_eq!(e["extended"], json!(true), "{name} {i}");
                flown.push(i);
            }
            let o = e.as_object_mut().unwrap();
            o.remove("extended");
            let mut p = p.clone();
            for v in [&mut p, &mut e] {
                if let Some(o) = v.as_object_mut() {
                    o.remove("optimumDelay");
                }
            }
            if p != e {
                // A sample whose probe or coast flight failed flies extended.
                assert!(p.get("error").is_some(), "{name} {i}: {p} became {e}");
            }
        }
        let started: Vec<u64> = log
            .messages
            .iter()
            .filter(|m| m["message"] == "start" && m["again"] == false)
            .map(|m| m["sample"].as_u64().expect("a sample"))
            .collect();
        assert_eq!(
            started,
            flown.iter().map(|&i| i as u64).collect::<Vec<_>>(),
            "{name}"
        );
        batches += 1;
        design_free(h);
    }
    assert!(batches > 0);
}

#[test]
fn a_point_is_where_the_hooks_say() {
    // Every evaluation hook's point is a whole one: its orientation a unit quaternion.
    let a = with_hook("wind", |_, v| {
        let q = &v[7..11];
        let n = q.iter().map(|x| x * x).sum::<f64>();
        assert!((n - 1.0).abs() < 1e-9, "{q:?}");
        assert!(v[..POINT].iter().all(|x| x.is_finite()));
        0
    });
    assert!(summary(&a, "maxAltitude") > 10.0);
}

#[test]
fn a_stage_is_separated_and_lit_by_actions() {
    // The two-stage rocket separates its booster and lights its sustainer at 1.535 s: both skipped, then done by the
    // post step hook at 2.5 s (stage 1 the booster, stage 0 the sustainer, as the start message lists them).
    let c = case("ork_public_examples_two-stage-high-power-rocket_ork__0.json");
    let h = design(&c);
    let acted = Rc::new(std::cell::Cell::new(false));
    let seen = acted.clone();
    let message = move |m: &Value, _: &mut [f64]| -> i32 {
        if m["message"] == "start" {
            assert_eq!(m["stages"][0]["name"], "Sustainer");
            assert_eq!(m["stages"][1]["name"], "Booster");
        }
        let late = m["time"].as_f64().is_some_and(|t| t > 1.0);
        let staging = m["type"] == "STAGE_SEPARATION" || m["type"] == "IGNITION";
        i32::from(m["message"] == "event" && late && staging && !seen.get())
    };
    let hook = move |_: u32, v: &mut [f64]| -> i32 {
        if !acted.get() && v[0] >= 2.5 {
            v[step::ACTION_COUNT] = 2.0;
            v[step::ACTIONS..step::ACTIONS + 6].copy_from_slice(&[
                f64::from(ACTION_SEPARATE),
                1.0,
                0.0,
                f64::from(ACTION_IGNITE),
                0.0,
                0.0,
            ]);
            acted.set(true);
        }
        0
    };
    let (a, _) = extended(
        h,
        "flight",
        &c["flights"][0],
        &["event", "postStep"],
        Box::new(message),
        Box::new(hook),
    );
    let a = a.expect("a flight");
    let at = |kind: &str| event_times(&a, kind);
    let separated = at("STAGE_SEPARATION");
    assert!(
        separated.len() == 1 && (2.5..2.55).contains(&separated[0]),
        "{separated:?}"
    );
    let lit: Vec<f64> = at("IGNITION").into_iter().filter(|&t| t > 0.0).collect();
    assert!(lit.len() == 1 && (2.5..2.55).contains(&lit[0]), "{lit:?}");
    assert_eq!(a.json["branches"].as_array().map(Vec::len), Some(2));
    design_free(h);
}
