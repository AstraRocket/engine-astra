//! The MMRocket model held to mmrocket-sim's own answers, and its two fixes that OpenRocket does not have against
//! OpenRocket's behavior with the model off: the bases of a centerline with in-line pods, and a late motor's thrust
//! curve points.
//!
//! `mmrocket/aero.json` holds each design and the drag, CP and CNa mmrocket-sim's shipped engine gives it on its
//! Supersonic model, its drag with a nozzle's motor burning, and the flights of those both engines give one mass and
//! CG, written by goldens/mmrocket.mjs. Its forces on a turning rocket are held in src/front/aero/mmrocket_forces.rs.
//!
//! `mmrocket/inline_pod_bases.json` holds each design and the base drag mmrocket-sim v0.249's shipped engine gives it
//! on its Supersonic model, power off and on, at `machs`. Its designs carry no fins: the two engines book a fin's base
//! drag in different columns.
//!
//! `mmrocket/kbf_airfoil_fins.json` holds each design and the drag mmrocket-sim v0.249's shipped engine gives its fin
//! set with Rogers Kbf on and its Supersonic model off, at `machs`. The fins have an airfoil cross section and name no
//! airfoil section.
//!
//! `mmrocket/kbf_noses.json` holds eight nose shapes and the drag mmrocket-sim v0.249's shipped engine gives each
//! rocket with Rogers Kbf on and its Supersonic model off, power off, at `machs` from 0.3 to 6.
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
        nozzle_exit_diameter: None,
        published_nozzle_exit: None,
        published_nozzle_throat: None,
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

/// Relative, just above the largest difference between the engines that is not the model's (6e-7).
const AERO_LIMIT: f64 = 1e-6;

#[test]
fn drag_cp_and_cna_match_mmrocket_sim() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let designs = recorded["designs"].as_array().expect("designs");
    let mut failed = Vec::new();
    for case in designs {
        let mut d = build_design(&case["tree"]).expect("a design");
        d.set_aero_model("mmrocket").expect("the model");
        let mut most = (0.0, String::new());
        for want in case["answers"].as_array().expect("answers") {
            let mut options = recorded["sweep"].clone();
            options["aoaDeg"] = want["aoaDeg"].clone();
            let s = d.aero_sweep(&options).expect("a sweep");
            for (name, got) in [("cd", &s.power_off.total), ("cp", &s.cp), ("cna", &s.cna)] {
                let want_row = want[name].as_array().expect("a row");
                assert_eq!(got.len(), want_row.len(), "{}", case["id"]);
                for (i, (g, w)) in got.iter().zip(want_row).enumerate() {
                    let w = w.as_f64();
                    let off = match (*g, w) {
                        (None, None) => 0.0,
                        (Some(g), Some(w)) => (g - w).abs() / w.abs().max(1e-3),
                        _ => f64::INFINITY,
                    };
                    if off > most.0 {
                        let at = format!("{name} at Mach {:?}, {} deg", s.machs[i], want["aoaDeg"]);
                        most = (off, format!("{at}: {g:?}, mmrocket-sim {w:?}"));
                    }
                }
            }
        }
        if most.0 > AERO_LIMIT {
            failed.push(format!(
                "{}: {} ({:.1e} relative)",
                case["id"], most.1, most.0
            ));
        }
    }
    assert!(
        failed.is_empty(),
        "{} of {} designs differ from mmrocket-sim:\n{}",
        failed.len(),
        designs.len(),
        failed.join("\n")
    );
}

/// Each design's drag with one motor burning in each recorded mount, its stage's nozzle half as wide.
#[test]
fn drag_with_a_nozzle_burning_matches_mmrocket_sim() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let row = |v: &Value| -> Vec<f64> {
        let row = v.as_array().expect("a row").iter();
        row.map(|x| x.as_f64().expect("a number")).collect()
    };
    let spec = &recorded["nozzleMotor"];
    let mut options = recorded["sweep"].clone();
    options["aoaDeg"] = json!(0);
    let mut failed = Vec::new();
    let mut held = 0;
    for case in recorded["designs"].as_array().expect("designs") {
        let Some(burning) = case.get("burning") else {
            continue;
        };
        held += 1;
        let nozzles = burning["nozzles"].as_array().expect("nozzles");
        let mut tree = case["tree"].clone();
        for stage in tree["components"].as_array_mut().expect("stages") {
            if let Some(n) = nozzles.iter().find(|n| n["stage"] == stage["id"]) {
                stage["nozzleExitDiameter"] = n["exit"].clone();
            }
        }
        let mut d = build_design(&tree).expect("a design");
        d.set_aero_model("mmrocket").expect("the model");
        for n in nozzles {
            let m = motor(
                &row(&spec["times"]),
                &row(&spec["thrusts"]),
                &row(&spec["masses"]),
                n["diameter"].as_f64().expect("a diameter"),
                spec["length"].as_f64().expect("a length"),
            );
            d.set_motor_by_id(n["mount"].as_str().expect("a mount"), &m)
                .expect("a motor");
        }
        let s = d.aero_sweep(&options).expect("a sweep");
        let want = row(&burning["cd"]);
        assert_eq!(s.power_on.total.len(), want.len(), "{}", case["id"]);
        for (i, (g, w)) in s.power_on.total.iter().zip(want).enumerate() {
            let g = g.unwrap_or(f64::INFINITY);
            if (g - w).abs() > AERO_LIMIT * w.abs().max(1e-3) {
                let mach = s.machs[i];
                failed.push(format!(
                    "{} at Mach {mach:?}: {g}, mmrocket-sim {w}",
                    case["id"]
                ));
            }
        }
    }
    assert!(held > 0);
    assert!(
        failed.is_empty(),
        "drag with a nozzle burning that differs from mmrocket-sim:\n{}",
        failed.join("\n")
    );
}

/// Relative: the two OpenRocket versions' own flight code moves these flights by up to 0.55%.
const FLIGHT_LIMIT: f64 = 0.01;

/// What a throat does to a flight's apogee and top speed, as a ratio: just above the largest difference from
/// mmrocket-sim, 2.5e-4 (3 cm on fuzz/1-19's 243 m). The time to apogee is left out: it lands on a step's time.
const TAILOFF_LIMIT: f64 = 3e-4;

/// The one-stage designs flown with a typed exit and a motor that tails off, with and without a throat: what the throat
/// does to each figure (the tail-off, mmrocket-sim's since v0.265) matches what it does in mmrocket-sim.
#[test]
fn the_tailoff_moves_flights_as_in_mmrocket_sim() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/tailoff.json")).expect("the answers");
    let set = &recorded["flight"];
    let options = json!({
        "launchRodLength": set["rodLength"], "launchRodAngle": set["rodAngle"],
        "windAverage": set["windAverage"], "windStdDeviation": set["windStdDeviation"],
        "timeStep": set["timeStep"], "maxTime": set["maxTime"]
    });
    let spec = &recorded["motor"];
    let row = |v: &Value| -> Vec<f64> {
        let row = v.as_array().expect("a row").iter();
        row.map(|x| x.as_f64().expect("a number")).collect()
    };
    let mut failed = Vec::new();
    let mut moved = 0;
    let flights = recorded["flights"].as_array().expect("flights");
    for case in flights {
        let n = &case["nozzle"];
        let fly = |throat: bool| {
            let mut tree = case["tree"].clone();
            tree["components"][0]["nozzleExitDiameter"] = n["exit"].clone();
            let mut d = build_design(&tree).expect("a design");
            let mut m = motor(
                &row(&spec["times"]),
                &row(&spec["thrusts"]),
                &row(&spec["masses"]),
                n["diameter"].as_f64().expect("a diameter"),
                spec["length"].as_f64().expect("a length"),
            );
            if throat {
                m.published_nozzle_throat = n["throat"].as_f64();
            }
            d.set_motor_by_id(n["mount"].as_str().expect("a mount"), &m)
                .expect("a motor");
            d.set_aero_model("mmrocket").expect("the model");
            d.flight(&options).expect("a flight").expanded()
        };
        let (without, with) = (fly(false), fly(true));
        for name in ["maxAltitude", "maxVelocity"] {
            let w = &case["withThroat"][name];
            let w =
                w.as_f64().expect("a number") / case["without"][name].as_f64().expect("a number");
            let g = with["summary"][name].as_f64().unwrap_or(f64::NAN)
                / without["summary"][name].as_f64().unwrap_or(f64::NAN);
            if (w - 1.0).abs() > 1e-6 {
                moved += 1;
            }
            let off = (g - w).abs();
            if off.is_nan() || off > TAILOFF_LIMIT {
                failed.push(format!(
                    "{}: {name} moves by {g}, in mmrocket-sim {w}",
                    case["id"]
                ));
            }
        }
    }
    assert!(moved > 0, "the throat moved no figure");
    assert!(
        failed.is_empty(),
        "{} of {} flights' tail-off differs from mmrocket-sim:\n{}",
        failed.len(),
        flights.len(),
        failed.join("\n")
    );
}

#[test]
fn flights_match_mmrocket_sim() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let set = &recorded["flight"];
    let options = json!({
        "launchRodLength": set["rodLength"], "launchRodAngle": set["rodAngle"],
        "windAverage": set["windAverage"], "windStdDeviation": set["windStdDeviation"],
        "timeStep": set["timeStep"], "maxTime": set["maxTime"]
    });
    let mut failed = Vec::new();
    let mut flown = 0;
    for case in recorded["designs"].as_array().expect("designs") {
        let Some(want) = case.get("flight") else {
            continue;
        };
        flown += 1;
        let mut d = build_design(&case["tree"]).expect("a design");
        for call in want["calls"].as_array().expect("calls") {
            let mount = call[1].as_str().expect("a mount");
            if call[0] == "setMotorIgnitionById" {
                let event = call[2].as_str().expect("an event");
                d.set_motor_ignition_by_id(mount, event, call[3].as_f64().unwrap_or(0.0))
                    .expect("an ignition");
                continue;
            }
            let m = &call[2];
            let row = |key: &str| -> Vec<f64> {
                let row = m[key].as_array().expect("a row").iter();
                row.map(|x| x.as_f64().expect("a number")).collect()
            };
            let number = |key: &str| m[key].as_f64().expect("a number");
            let mut input = motor(
                &row("times"),
                &row("thrusts"),
                &row("masses"),
                number("diameter"),
                number("length"),
            );
            input.cg_x = number("cgX");
            input.ejection_delay = number("ejectionDelay");
            d.set_motor_by_id(mount, &input).expect("a motor");
        }
        d.set_aero_model("mmrocket").expect("the model");
        let flight = d.flight(&options).expect("a flight").expanded();
        for (name, w) in want["want"].as_object().expect("figures") {
            let w = w.as_f64().expect("a number");
            let g = flight["summary"][name].as_f64().unwrap_or(f64::NAN);
            let off = (g / w - 1.0).abs();
            if off.is_nan() || off > FLIGHT_LIMIT {
                failed.push(format!("{}: {name} {g}, mmrocket-sim {w}", case["id"]));
            }
        }
    }
    assert!(flown > 0);
    assert!(
        failed.is_empty(),
        "flights that differ from mmrocket-sim:\n{}",
        failed.join("\n")
    );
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

/// The fin set's drag at each Mach number of `machs`, with Rogers Kbf alone or with no model.
fn kbf_alone_fin_drag(tree: &Value, machs: &[Value], kbf: bool) -> Vec<f64> {
    let mut d = build_design(tree).expect("a design");
    d.set_rogers_kbf(kbf);
    d.set_supersonic_aero(false);
    let at = |mach: &Value| {
        let options = json!({
            "machMin": mach, "machMax": mach, "machStep": 1, "aoaDeg": 0, "thetaDeg": 0, "rollRate": 0
        });
        let sweep = d.aero_sweep(&options).expect("a sweep");
        let fins = sweep
            .components
            .iter()
            .find(|c| c.type_name.ends_with("FinSet"));
        fins.expect("a fin set").cd[0].expect("a number")
    };
    machs.iter().map(at).collect()
}

/// Kbf alone gives a fin of airfoil cross section its thickness wave drag in place of the blunt leading edge's
/// pressure drag, as the Supersonic model does (mmrocket-sim since its v0.075).
#[test]
fn kbf_alone_matches_mmrocket_sim_on_airfoil_fins() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/kbf_airfoil_fins.json")).expect("the answers");
    let machs = recorded["machs"].as_array().expect("machs");
    for case in recorded["designs"].as_array().expect("designs") {
        let name = &case["name"];
        let want = case["fins"].as_array().expect("drag");
        let got = kbf_alone_fin_drag(&case["tree"], machs, true);
        let stock = kbf_alone_fin_drag(&case["tree"], machs, false);
        assert_eq!(got.len(), want.len(), "{name}");
        for ((g, w), mach) in got.iter().zip(want).zip(machs) {
            let w = w.as_f64().expect("a number");
            assert!(
                (g / w - 1.0).abs() <= AERO_LIMIT,
                "{name} at Mach {mach}: {g}, mmrocket-sim {w}"
            );
        }
        // OpenRocket's blunt edge is still charged with no model on: its drag is another at every Mach number.
        assert!(got.iter().zip(&stock).all(|(g, s)| g != s), "{name}");
    }
}

/// Power-off drag at each Mach number of `machs` with these models on.
fn drag_with(tree: &Value, machs: &[Value], kbf: bool, supersonic: bool) -> Vec<f64> {
    let mut d = build_design(tree).expect("a design");
    d.set_rogers_kbf(kbf);
    d.set_supersonic_aero(supersonic);
    // mmrocket-sim's stubby nose floor comes with Kbf; astra's is a flag of its own.
    d.set_stubby_nose_floor(kbf || supersonic);
    let at = |mach: &Value| {
        let options = json!({
            "machMin": mach, "machMax": mach, "machStep": 1, "aoaDeg": 0, "thetaDeg": 0, "rollRate": 0
        });
        let sweep = d.aero_sweep(&options).expect("a sweep");
        sweep.power_off.total[0].expect("a number")
    };
    machs.iter().map(at).collect()
}

/// Kbf without the supersonic model gives an ogive nose the Fleeman wave drag, keeping its joint-slope curve to Mach
/// 0.8 and blending into the Fleeman one by Mach 1 (mmrocket-sim since 2026-10-11). The supersonic model's own curve
/// is another below Mach 1, and Classic takes neither.
#[test]
fn kbf_alone_matches_mmrocket_sim_on_noses() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/kbf_noses.json")).expect("the answers");
    let machs = recorded["machs"].as_array().expect("machs");
    let mut blended = 0;
    for case in recorded["designs"].as_array().expect("designs") {
        let name = &case["name"];
        let want = case["total"].as_array().expect("drag");
        let got = drag_with(&case["tree"], machs, true, false);
        assert_eq!(got.len(), want.len(), "{name}");
        for ((g, w), mach) in got.iter().zip(want).zip(machs) {
            let w = w.as_f64().expect("a number");
            assert!(
                (g / w - 1.0).abs() <= AERO_LIMIT,
                "{name} at Mach {mach}: {g}, mmrocket-sim {w}"
            );
        }
        // At Mach 0.3 Kbf alone is on its kept curve; where the supersonic model's Fleeman curve is another there,
        // this nose is one the blend applies to.
        let both = drag_with(&case["tree"], machs, true, true);
        if got[0] != both[0] {
            blended += 1;
        }
    }
    assert!(blended >= 4, "{blended} noses took the blend");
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

/// Every part's `key`, in a design.
fn set_all(v: &mut Value, key: &str, to: Option<&Value>) {
    for part in v.as_array_mut().into_iter().flatten() {
        if let Some(children) = part.get_mut("children") {
            set_all(children, key, to);
        }
        let part = part.as_object_mut().expect("a part");
        if part["type"] == "stage" {
            continue;
        }
        part.remove(key);
        if let Some(to) = to {
            part.insert(key.to_string(), to.clone());
        }
    }
}

fn total_drag(tree: &Value, model: &str, sweep: &Value) -> Vec<f64> {
    let mut d = build_design(tree).expect("a design");
    d.set_aero_model(model).expect("the model");
    let s = d.aero_sweep(sweep).expect("a sweep");
    let row = s.power_off.total.iter();
    row.map(|x| x.expect("a number")).collect()
}

/// `mmrocket/roughness.json` holds one design at four typed roughnesses and the drag mmrocket-sim v0.249's shipped
/// engine gives each on its Supersonic model.
#[test]
fn a_typed_roughness_matches_mmrocket_sim() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/roughness.json")).expect("the answers");
    for case in recorded["designs"].as_array().expect("designs") {
        let got = total_drag(&case["tree"], "mmrocket", &recorded["sweep"]);
        let want = case["cd"].as_array().expect("a row");
        assert_eq!(got.len(), want.len());
        for (g, w) in got.iter().zip(want) {
            let w = w.as_f64().expect("a number");
            assert!((g - w).abs() <= AERO_LIMIT * w, "{g}, mmrocket-sim {w}");
        }
    }
}

#[test]
fn a_typed_roughness_flies_in_place_of_the_finish_on_both_models() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/roughness.json")).expect("the answers");
    let sweep = &recorded["sweep"];
    let with = |finish: &str, roughness: Option<f64>| {
        let mut tree = recorded["designs"][0]["tree"].clone();
        set_all(&mut tree["components"], "finish", Some(&json!(finish)));
        let roughness = roughness.map(|r| json!(r));
        set_all(&mut tree["components"], "roughness", roughness.as_ref());
        tree
    };
    for model in ["openrocket", "mmrocket"] {
        let drag = |finish, roughness| total_drag(&with(finish, roughness), model, sweep);
        let (smooth, normal) = (drag("smooth", None), drag("normal", None));
        // A finish's own roughness, typed, is that finish to the bit, whatever finish the part names.
        assert_eq!(drag("rough", Some(20.0e-6)), smooth, "{model}");
        let between = drag("smooth", Some(35.0e-6));
        for ((s, b), n) in smooth.iter().zip(&between).zip(&normal) {
            assert!(s < b && b < n, "{model}: {s}, {b}, {n}");
        }
    }
    for refused in [-1.0e-6, 501.0e-6] {
        let error = build_design(&with("smooth", Some(refused))).err();
        assert!(
            error.is_some_and(|e| e.contains("'roughness' is out of range")),
            "{refused}"
        );
    }
}

/// OpenRocket's model never reads a throat: its nozzle terms stop in one step at burnout, as desktop's do.
#[test]
fn without_the_model_a_throat_changes_nothing() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/tailoff.json")).expect("the answers");
    let case = &recorded["flights"][0];
    let n = &case["nozzle"];
    let spec = &recorded["motor"];
    let row = |v: &Value| -> Vec<f64> {
        let row = v.as_array().expect("a row").iter();
        row.map(|x| x.as_f64().expect("a number")).collect()
    };
    let fly = |model: &str, throat: bool| {
        let mut tree = case["tree"].clone();
        tree["components"][0]["nozzleExitDiameter"] = n["exit"].clone();
        let mut d = build_design(&tree).expect("a design");
        let mut m = motor(
            &row(&spec["times"]),
            &row(&spec["thrusts"]),
            &row(&spec["masses"]),
            n["diameter"].as_f64().expect("a diameter"),
            spec["length"].as_f64().expect("a length"),
        );
        if throat {
            m.published_nozzle_throat = n["throat"].as_f64();
        }
        d.set_motor_by_id(n["mount"].as_str().expect("a mount"), &m)
            .expect("a motor");
        d.set_aero_model(model).expect("the model");
        d.flight(&json!({ "launchRodLength": 1.0 }))
            .expect("a flight")
            .expanded()["summary"]
            .clone()
    };
    assert_eq!(fly("openrocket", true), fly("openrocket", false));
    assert_ne!(fly("mmrocket", true), fly("mmrocket", false));
}

/// mmrocket-sim's spill hole: the MMRocket model scales a chute's Cd by 1 - (h/D)^2, the hole capped at 0.95 D, so the
/// chute lands faster by 1 / sqrt of that; OpenRocket's model has no spill hole and lands as if there were none.
#[test]
fn only_the_model_flies_a_spill_hole() {
    let fly = |model: &str, hole: Option<f64>| {
        let mut chute = json!({
            "type": "parachute", "id": "p", "diameter": 0.6, "cd": 0.8, "deployEvent": "apogee"
        });
        if let Some(h) = hole {
            chute["spillHoleDiameter"] = json!(h);
        }
        let tree = json!({ "components": [{ "type": "stage", "id": "s", "children": [
            { "type": "nosecone", "length": 0.2, "aftRadius": 0.025, "thickness": 0.002 },
            { "type": "bodytube", "length": 0.8, "outerRadius": 0.025, "thickness": 0.001, "children": [
                { "type": "trapezoidfinset", "finCount": 3, "rootChord": 0.1, "tipChord": 0.05,
                  "sweep": 0.04, "height": 0.07, "thickness": 0.003 },
                chute,
                { "type": "innertube", "id": "m", "length": 0.2, "outerRadius": 0.0195, "thickness": 0.001,
                  "motorMount": true, "position": { "method": "bottom", "offset": 0 } }
            ]}
        ]}]});
        let mut d = build_design(&tree).expect("a design");
        let m = motor(
            &[0.0, 0.1, 1.0, 1.1],
            &[0.0, 300.0, 200.0, 0.0],
            &[0.3, 0.29, 0.2, 0.19],
            0.038,
            0.2,
        );
        d.set_motor_by_id("m", &m).expect("a motor");
        d.set_aero_model(model).expect("the model");
        let summary = d
            .flight(&json!({ "launchRodLength": 1.0 }))
            .expect("a flight")
            .expanded()["summary"]
            .clone();
        summary["groundHitVelocity"]
            .as_f64()
            .expect("a landing speed")
    };
    assert_eq!(fly("openrocket", Some(0.12)), fly("openrocket", None));
    assert_eq!(fly("mmrocket", Some(-0.1)), fly("mmrocket", None));
    let ratio = |hole: f64| fly("mmrocket", Some(hole)) / fly("mmrocket", None);
    // A 0.12 m hole in a 0.6 m canopy leaves 0.96 of its Cd; a 1 m one is capped at 0.57 m, leaving 0.0975.
    assert!(
        (ratio(0.12) - 1.0 / 0.96f64.sqrt()).abs() < 1e-3,
        "{}",
        ratio(0.12)
    );
    assert!(
        (ratio(1.0) - 1.0 / 0.0975f64.sqrt()).abs() < 1e-2,
        "{}",
        ratio(1.0)
    );
}

/// mmrocket-sim's tumbling rule: on the MMRocket model a nose-heavy rocket whose recovery never opens keeps flying
/// nose first in calm air and lands fast; OpenRocket's model hands it to the tumble descent, as desktop does.
#[test]
fn only_the_model_keeps_a_nose_heavy_rocket_from_tumbling() {
    let fly = |model: &str| {
        let tree = json!({ "components": [{ "type": "stage", "id": "s", "children": [
            { "type": "nosecone", "length": 0.2, "aftRadius": 0.025, "thickness": 0.002 },
            { "type": "bodytube", "length": 0.8, "outerRadius": 0.025, "thickness": 0.001, "children": [
                { "type": "masscomponent", "mass": 0.4, "length": 0.05, "radius": 0.02,
                  "position": { "method": "top", "offset": 0 } },
                { "type": "trapezoidfinset", "finCount": 3, "rootChord": 0.1, "tipChord": 0.05,
                  "sweep": 0.04, "height": 0.07, "thickness": 0.003 },
                { "type": "parachute", "id": "p", "diameter": 0.6, "cd": 0.8, "deployEvent": "never" },
                { "type": "innertube", "id": "m", "length": 0.2, "outerRadius": 0.0195, "thickness": 0.001,
                  "motorMount": true, "position": { "method": "bottom", "offset": 0 } }
            ]}
        ]}]});
        let mut d = build_design(&tree).expect("a design");
        let m = motor(
            &[0.0, 0.1, 1.0, 1.1],
            &[0.0, 300.0, 200.0, 0.0],
            &[0.3, 0.29, 0.2, 0.19],
            0.038,
            0.2,
        );
        d.set_motor_by_id("m", &m).expect("a motor");
        d.set_aero_model(model).expect("the model");
        let flown = d
            .flight(&json!({ "launchRodLength": 1.0, "windAverage": 0.0, "windStdDeviation": 0.0 }))
            .expect("a flight")
            .expanded();
        let tumbled = flown["events"]
            .as_array()
            .expect("events")
            .iter()
            .any(|e| e["type"] == "TUMBLE");
        let landing = flown["summary"]["groundHitVelocity"]
            .as_f64()
            .expect("a landing speed");
        (tumbled, landing)
    };
    let (classic_tumbled, classic_landing) = fly("openrocket");
    let (model_tumbled, model_landing) = fly("mmrocket");
    assert!(classic_tumbled, "OpenRocket's model no longer tumbles it");
    assert!(!model_tumbled, "the MMRocket model tumbles it");
    assert!(
        model_landing > 2.0 * classic_landing,
        "{model_landing} against {classic_landing}"
    );
}

/// mmrocket-sim's "nozzle effects off" (a stage exit of 0 in its files, the host's `nozzleOff`): on the MMRocket model
/// such a stage flies neither a motor's own exit nor its published one, unless the stage has a typed exit. OpenRocket's
/// model does not read the mark, so the motor's own exit still flies, as desktop's does. An exit of 0 is a blank.
#[test]
fn only_on_the_model_a_stage_marked_off_flies_no_nozzle() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/tailoff.json")).expect("the answers");
    let case = &recorded["flights"][0];
    let n = &case["nozzle"];
    let spec = &recorded["motor"];
    let row = |v: &Value| -> Vec<f64> {
        let row = v.as_array().expect("a row").iter();
        row.map(|x| x.as_f64().expect("a number")).collect()
    };
    #[derive(Clone, Copy, PartialEq)]
    enum Exit {
        None,
        Own,
        Published,
    }
    let fly_typed = |model: &str, off: bool, exit: Exit, typed: Option<f64>| {
        let mut tree = case["tree"].clone();
        if off {
            tree["components"][0]["nozzleOff"] = json!(true);
        }
        if let Some(typed) = typed {
            tree["components"][0]["nozzleExitDiameter"] = json!(typed);
        }
        let mut d = build_design(&tree).expect("a design");
        let mut m = motor(
            &row(&spec["times"]),
            &row(&spec["thrusts"]),
            &row(&spec["masses"]),
            n["diameter"].as_f64().expect("a diameter"),
            spec["length"].as_f64().expect("a length"),
        );
        match exit {
            Exit::None => {}
            Exit::Own => m.nozzle_exit_diameter = n["exit"].as_f64(),
            Exit::Published => m.published_nozzle_exit = n["exit"].as_f64(),
        }
        d.set_motor_by_id(n["mount"].as_str().expect("a mount"), &m)
            .expect("a motor");
        d.set_aero_model(model).expect("the model");
        d.flight(&json!({ "launchRodLength": 1.0 }))
            .expect("a flight")
            .expanded()["summary"]
            .clone()
    };
    let fly = |model: &str, off: bool, exit: Exit| fly_typed(model, off, exit, None);
    let bare = fly("mmrocket", false, Exit::None);
    for exit in [Exit::Own, Exit::Published] {
        assert!(
            fly("mmrocket", false, exit) != bare,
            "the exit does not fly"
        );
        assert!(
            fly("mmrocket", true, exit) == bare,
            "a stage marked off leaves the nozzle on"
        );
        // An exit of 0 is a blank, not the mark.
        assert!(fly_typed("mmrocket", false, exit, Some(0.0)) == fly("mmrocket", false, exit));
    }
    // A typed stage exit flies whatever the mark says.
    let typed = n["exit"].as_f64();
    assert!(
        fly_typed("mmrocket", true, Exit::None, typed)
            == fly_typed("mmrocket", false, Exit::None, typed)
    );
    assert!(fly_typed("mmrocket", true, Exit::None, typed) != bare);
    assert!(fly("mmrocket", true, Exit::None) == bare);
    assert!(
        fly("openrocket", true, Exit::Own) == fly("openrocket", false, Exit::Own),
        "OpenRocket's model reads the mark"
    );
    assert!(fly("openrocket", true, Exit::Own) != fly("openrocket", false, Exit::None));
}
