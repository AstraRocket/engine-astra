//! A flight watched by the host's observer (sim/observer.rs, front/sim/observe.rs): on every design from an .ork
//! file, the watched flight and batch answer exactly what the unwatched ones answer, and what the observer is told is
//! what the answer holds: every event of each branch in order, each branch's points after its separation, each
//! point's values the series' to the bit. Neither a coast flight nor a probe flight reaches it.
use astra_kernel::api::{Answer, decode, design_call, design_free, design_new, helper};
use astra_kernel::front::sim::observe::{Observed, take_observed};
use serde_json::{Value, json};
use std::path::PathBuf;

fn cases() -> Vec<(String, Value)> {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/designs/cases");
    let mut out: Vec<(String, Value)> = std::fs::read_dir(&dir)
        .expect("cases")
        .filter_map(|e| {
            let name = e.ok()?.file_name().into_string().ok()?;
            name.starts_with("ork_").then_some(name)
        })
        .map(|name| {
            let text = std::fs::read_to_string(dir.join(&name)).expect("a case");
            (name, serde_json::from_str(&text).expect("case JSON"))
        })
        .collect();
    out.sort_by(|a, b| a.0.cmp(&b.0));
    assert!(!out.is_empty(), "no .ork designs in tests/designs/cases");
    out
}

/// The case's design, set up with its calls.
fn design(case: &Value) -> u32 {
    let unit = case["input"]["lengthUnit"].as_str().unwrap_or("cm");
    let h = design_new(&decode(&case["input"]["tree"]), unit).expect("a design");
    for call in case["calls"].as_array().map_or(&[][..], Vec::as_slice) {
        let call = call.as_array().expect("a call");
        let name = call[0].as_str().expect("a name");
        design_call(h, name, &call[1..]).expect("a setter");
    }
    h
}

/// The answer as bytes: its JSON and its columns, NaN's bits included.
fn bits(a: &Answer) -> (String, Vec<u64>) {
    (
        a.json.to_string(),
        a.floats.iter().map(|v| v.to_bits()).collect(),
    )
}

fn column<'a>(a: &'a Answer, v: &Value) -> &'a [f64] {
    let c = v["$f64"].as_array().expect("a column");
    let (start, len) = (
        c[0].as_u64().unwrap() as usize,
        c[1].as_u64().unwrap() as usize,
    );
    &a.floats[start..start + len]
}

#[test]
fn a_watched_flight_answers_as_an_unwatched_one_and_tells_what_it_holds() {
    let keys: Vec<String> =
        serde_json::from_value(helper("seriesKeys", &[]).expect("seriesKeys").json).expect("keys");
    let watch = json!({ "events": true, "steps": true });
    let mut flights = 0;
    let mut steps = 0;
    for (name, case) in cases() {
        let h = design(&case);
        for options in case["flights"].as_array().map_or(&[][..], Vec::as_slice) {
            take_observed();
            let plain = design_call(h, "flight", std::slice::from_ref(options));
            assert!(
                take_observed().is_empty(),
                "{name}: an unwatched flight told the observer"
            );
            let watched = design_call(h, "flight", &[options.clone(), watch.clone()]);
            let told = take_observed();
            let (plain, watched) = match (plain, watched) {
                (Ok(p), Ok(w)) => (p, w),
                (Err(p), Err(w)) => {
                    assert_eq!(p, w, "{name}");
                    continue;
                }
                (p, w) => panic!("{name}: {p:?} unwatched, {w:?} watched"),
            };
            assert_eq!(
                bits(&plain),
                bits(&watched),
                "{name}: watching changed the flight"
            );
            flights += 1;
            steps += check_told(&name, &watched, &told, &keys);
        }
        design_free(h);
    }
    assert!(
        flights > 50 && steps > 10_000,
        "{flights} flights, {steps} points"
    );
}

/// What the observer was told against the answer; the points it was told.
fn check_told(name: &str, a: &Answer, told: &[Observed], keys: &[String]) -> usize {
    let begins: Vec<&Value> = told
        .iter()
        .filter_map(|o| o.json.as_ref())
        .filter(|j| j["message"] == "begin")
        .collect();
    assert_eq!(begins.len(), 1, "{name}: one flight begins");
    assert_eq!(begins[0]["sample"], Value::Null, "{name}");
    let branches: Vec<&Value> = match a.json["branches"].as_array() {
        Some(b) => b.iter().collect(),
        None => vec![&a.json],
    };
    let mut points = 0;
    for (b, branch) in branches.iter().enumerate() {
        let b32 = b as u32;
        let announced: Vec<&Value> = told
            .iter()
            .filter_map(|o| o.json.as_ref())
            .filter(|j| j["message"] == "branch" && j["branch"] == b)
            .collect();
        assert_eq!(announced.len(), 1, "{name}: branch {b} begins once");
        if let Some(n) = branch.get("name") {
            assert_eq!(&announced[0]["branchName"], n, "{name}: branch {b}'s name");
        }
        // Its events: the answer's, after the separation a later branch starts at.
        let events = branch["events"].as_array().expect("events");
        let from = if b == 0 {
            0
        } else {
            events
                .iter()
                .position(|e| e["type"] == "STAGE_SEPARATION")
                .map_or(0, |i| i + 1)
        };
        let got: Vec<Value> = told
            .iter()
            .filter_map(|o| o.json.as_ref())
            .filter(|j| j["message"] == "event" && j["branch"] == b)
            .map(|j| {
                let mut e = j.as_object().unwrap().clone();
                for k in ["message", "sample", "branch"] {
                    e.remove(k);
                }
                Value::Object(e)
            })
            .collect();
        assert_eq!(got, events[from..], "{name}: branch {b}'s events");
        // Its points: the answer's rows after its start, each value the series' to the bit.
        let series = &branch["series"];
        let time = column(a, &series["time"]);
        let start = if b == 0 || from == 0 {
            f64::NEG_INFINITY
        } else {
            events[from - 1]["time"].as_f64().unwrap()
        };
        let rows: Vec<usize> = (0..time.len()).filter(|&i| time[i] > start).collect();
        let stepped: Vec<&Observed> = told
            .iter()
            .filter(|o| o.step.is_some_and(|(s, br)| s == -1 && br == b32))
            .collect();
        assert_eq!(stepped.len(), rows.len(), "{name}: branch {b}'s points");
        for (o, &i) in stepped.iter().zip(&rows) {
            assert_eq!(o.values.len(), keys.len());
            for (k, key) in keys.iter().enumerate() {
                let Some(col) = series.get(key) else { continue };
                let col = column(a, col);
                if col.is_empty() {
                    continue;
                }
                assert_eq!(
                    o.values[k].to_bits(),
                    col[i].to_bits(),
                    "{name}: branch {b} point {i} {key}"
                );
            }
        }
        points += rows.len();
    }
    points
}

#[test]
fn a_watched_batch_answers_as_an_unwatched_one_and_begins_each_sample() {
    let watch = json!({ "events": true, "steps": false });
    let mut samples = 0;
    for (name, case) in cases() {
        let Some(request) = case.get("batch") else {
            continue;
        };
        let h = design(&case);
        take_observed();
        let plain = design_call(h, "batch", std::slice::from_ref(request)).expect("a batch");
        let watched = design_call(h, "batch", &[request.clone(), watch.clone()]).expect("a batch");
        let told = take_observed();
        assert_eq!(
            bits(&plain),
            bits(&watched),
            "{name}: watching changed the batch"
        );
        assert!(
            told.iter().all(|o| o.step.is_none()),
            "{name}: steps not asked for"
        );
        let rows = watched.json.as_array().expect("rows");
        for (i, row) in rows.iter().enumerate() {
            let begins = told
                .iter()
                .filter_map(|o| o.json.as_ref())
                .filter(|j| j["message"] == "begin" && j["sample"] == i)
                .count();
            if row.get("error").is_none() {
                assert!(begins >= 1, "{name}: sample {i} began");
                samples += 1;
            }
        }
        design_free(h);
    }
    assert!(samples > 50, "{samples} samples");
}

#[test]
fn a_bad_observe_argument_is_refused() {
    let (_, case) = cases().into_iter().next().unwrap();
    let h = design(&case);
    let options = case["flights"][0].clone();
    for (bad, message) in [
        (json!(true), "observe must be an object or null"),
        (json!({ "events": 1 }), "observe.events must be a boolean"),
    ] {
        assert_eq!(
            design_call(h, "flight", &[options.clone(), bad]).unwrap_err(),
            message
        );
    }
    design_free(h);
    take_observed();
}
