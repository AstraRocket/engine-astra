//! The MMRocket model's two fixes that OpenRocket does not have, held to mmrocket-sim's own answers, and OpenRocket's
//! behavior with the model off: the bases of a centerline with in-line pods, and a late motor's thrust curve points.
//!
//! `mmrocket/inline_pod_bases.json` holds each design and the base drag mmrocket-sim v0.249's shipped engine gives it
//! on its Supersonic model, power off and on, at `machs`. Its designs carry no fins: the two engines book a fin's base
//! drag in different columns.
use astra_kernel::front::design::{Design, MotorInput, build_design};
use serde_json::{Value, json};

fn motor(times: &[f64], thrusts: &[f64], masses: &[f64], diameter: f64, length: f64) -> MotorInput {
    MotorInput {
        designation: "K".to_string(),
        diameter,
        length,
        times: times.to_vec(),
        thrusts: thrusts.to_vec(),
        masses: masses.to_vec(),
        cg_x: length / 2.0,
        ejection_delay: 5.0,
        published_nozzle_exit: None,
    }
}

fn design(tree: &Value, mmrocket: bool) -> Design {
    let mut d = build_design(tree).expect("a design");
    let m = motor(
        &[0.0, 0.1, 1.0, 1.1],
        &[0.0, 300.0, 200.0, 0.0],
        &[0.3, 0.29, 0.2, 0.19],
        0.038,
        0.2,
    );
    d.set_motor_by_id("m", &m).expect("a motor");
    d.set_rogers_kbf(mmrocket);
    d.set_supersonic_aero(mmrocket);
    d
}

/// Base drag, power off and on.
fn bases(d: &mut Design, mach_max: f64) -> (Vec<f64>, Vec<f64>) {
    let options = json!({
        "machMin": 0.3, "machMax": mach_max, "machStep": 0.5, "aoaDeg": 0, "thetaDeg": 0, "rollRate": 0
    });
    let s = d.aero_sweep(&options).expect("a sweep");
    let numbers = |v: &[Option<f64>]| v.iter().map(|x| x.expect("a number")).collect();
    (numbers(&s.power_off.base), numbers(&s.power_on.base))
}

#[test]
fn inline_pod_bases_match_mmrocket_sim() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/inline_pod_bases.json")).expect("the answers");
    for case in recorded["designs"].as_array().expect("designs") {
        let name = &case["name"];
        let (off, on) = bases(&mut design(&case["tree"], true), 2.31);
        for (got, want) in [(off, &case["powerOff"]), (on, &case["powerOn"])] {
            let want = want.as_array().expect("base drag");
            assert_eq!(got.len(), want.len(), "{name}");
            for (g, w) in got.iter().zip(want) {
                let w = w.as_f64().expect("a number");
                assert!((g - w).abs() <= 1e-14, "{name}: {g}, mmrocket-sim {w}");
            }
        }
    }
}

/// A boat tail in an in-line pod at the aft end, then the same tail in the stage itself.
#[test]
fn without_the_model_an_inline_pod_keeps_openrockets_base() {
    let tail = json!({"type": "transition", "shape": "conical", "length": 0.1, "foreRadius": 0.05,
        "aftRadius": 0.04, "thickness": 0.002});
    let pod = json!({"type": "podset", "instanceCount": 1, "radiusMethod": "free", "radiusOffset": 0,
        "angleOffset": 0, "position": {"method": "top", "offset": 1}, "children": [tail.clone()]});
    let tree = |inside: bool| {
        let mount = json!({"type": "innertube", "id": "m", "length": 0.2, "outerRadius": 0.02, "thickness": 0.0005,
            "motorMount": true, "position": {"method": "bottom", "offset": 0}});
        let mut children = vec![mount];
        if inside {
            children.push(pod.clone());
        }
        let mut line = vec![
            json!({"type": "nosecone", "shape": "ogive", "length": 0.3, "aftRadius": 0.05, "thickness": 0.002}),
            json!({"type": "bodytube", "length": 1, "outerRadius": 0.05, "thickness": 0.002, "children": children}),
        ];
        if !inside {
            line.push(tail.clone());
        }
        json!({"components": [{"type": "stage", "children": line}]})
    };
    let base = |inside: bool, mmrocket: bool| bases(&mut design(&tree(inside), mmrocket), 0.3).0[0];
    assert_eq!(base(true, true), base(false, true));
    // OpenRocket charges the tube its whole base besides the tail's: the tube's is (5/4)^2 of it.
    let tail_alone = base(false, false);
    assert!((base(true, false) / tail_alone - (1.0 + 1.5625)).abs() < 1e-12);
}

#[test]
fn a_late_motor_steps_on_its_curve_points_only_with_the_model() {
    let times = [
        0.0, 0.017, 0.044, 0.087, 0.131, 0.221, 0.337, 0.469, 0.606, 0.727, 0.839, 0.94, 1.097,
    ];
    let thrusts = [
        0.0, 18.0, 30.0, 22.0, 7.0, 12.0, 8.0, 11.0, 6.0, 9.0, 4.0, 5.0, 0.0,
    ];
    let masses = [
        0.026, 0.026, 0.025, 0.023, 0.022, 0.021, 0.020, 0.019, 0.018, 0.017, 0.016, 0.015, 0.014,
    ];
    let tree = json!({"components": [{"type": "stage", "children": [
        {"type": "nosecone", "length": 0.07, "aftRadius": 0.012, "thickness": 0.001},
        {"type": "bodytube", "length": 0.42, "outerRadius": 0.012, "thickness": 0.0005, "children": [
            {"type": "trapezoidfinset", "finCount": 3, "rootChord": 0.05, "tipChord": 0.03, "sweep": 0.02,
                "height": 0.05, "thickness": 0.002},
            {"type": "innertube", "id": "m", "length": 0.07, "outerRadius": 0.0095, "thickness": 0.0005,
                "motorMount": true, "position": {"method": "bottom", "offset": 0}}]}]}]});
    let points_hit = |mmrocket: bool, delay: f64| {
        let mut d = build_design(&tree).expect("a design");
        let m = motor(&times, &thrusts, &masses, 0.018, 0.07);
        d.set_motor_by_id("m", &m).expect("a motor");
        d.set_motor_ignition_by_id("m", "launch", delay)
            .expect("an ignition");
        d.set_rogers_kbf(mmrocket);
        d.set_supersonic_aero(mmrocket);
        let options = json!({"launchRodLength": 1.5, "timeStep": 0.1, "maxTime": 20});
        let flight = d.flight(&options).expect("a flight").expanded();
        let flown: Vec<f64> = flight["series"]["time"]
            .as_array()
            .expect("times")
            .iter()
            .filter_map(Value::as_f64)
            .collect();
        // The shortest step is 1 ms, so a point can be passed by that much.
        let hit = |p: f64| flown.iter().any(|t| (t - (delay + p)).abs() < 1.1e-3);
        times.iter().filter(|&&p| hit(p)).count()
    };
    assert_eq!(points_hit(true, 0.0), times.len());
    assert_eq!(points_hit(false, 0.0), times.len());
    assert_eq!(points_hit(true, 0.537), times.len());
    assert!(points_hit(false, 0.537) < times.len() / 2);
}
