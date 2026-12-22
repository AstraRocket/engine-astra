//! The rasaeroA model is the MMRocket model with RASAero II's viscous crossflow in place of Galejs' body lift, its
//! modified Newtonian fins where they out-lift the linear ones, its Modified Barrowman nose, flare and fin count below
//! Mach 1, its supersonic nose, flare, boat-tail and fin lift charts, and its drag buildup: skin friction and form drag,
//! body and fin base drag, and nose, flare, boat-tail and fin wave drag. Each is subsonic to Mach 0.9 and supersonic
//! from 1.05 with a straight line between. Rail buttons keep OpenRocket's drag unless a flight's or a sweep's options ask
//! for RASAero II's rail guide (`railGuide: "rasaero"`).
//!
//! On every design of `mmrocket/aero.json` (Mach 0.25 to 5), at zero angle of attack: below Mach 0.9 the lift is
//! Modified Barrowman's, the same at every Mach, and more than the MMRocket model's at the lowest Mach on most designs,
//! as a nose and a flare grow with the body behind them and the fins carry their full body carryover (a design with
//! tube fins, which RASAero does not have, keeps their Mach effect). From Mach 1.05 the lift is RASAero's charts', not MMRocket's. Lift, CP and drag are
//! joined across Mach 0.9 to 1.05, so none of them steps there.
//!
//! RASAero II's atmosphere (`atmosphere: "rasaero"` in a flight's options) flies only on the rasaeroA model.
use astra_kernel::front::design::{Design, MotorInput, build_design};
use serde_json::{Value, json};

#[test]
fn rasaero_adds_subsonic_lift_reads_its_supersonic_charts_and_joins_both_regimes() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let designs = recorded["designs"].as_array().expect("designs");
    let mut lift_added = 0;
    let mut charts_read = 0;
    // A hair either side of each end of the bridge.
    let joins: Vec<Value> = [0.9, 1.05]
        .iter()
        .map(|&at: &f64| {
            let mut o = recorded["sweep"].clone();
            o["machMin"] = (at - 1e-4).into();
            o["machMax"] = (at + 1e-4).into();
            o["machStep"] = 1e-4.into();
            o["aoaDeg"] = 0.0.into();
            o
        })
        .collect();
    for case in designs {
        let mut sweeps = Vec::new();
        let mut bridge = Vec::new();
        let mut length = 0.0;
        for model in ["mmrocket", "rasaeroA"] {
            let mut d = build_design(&case["tree"]).expect("a design");
            d.set_aero_model(model).expect("the model");
            let mut options = recorded["sweep"].clone();
            options["aoaDeg"] = 0.0.into();
            sweeps.push(d.aero_sweep(&options).expect("a sweep"));
            if model == "rasaeroA" {
                length = d.static_info().expect("static info").length.unwrap_or(1.0);
                for o in &joins {
                    bridge.push(d.aero_sweep(o).expect("a sweep"));
                }
            }
        }
        let (mm, ra) = (&sweeps[0], &sweeps[1]);
        let id = &case["id"];
        let mut read = false;
        // RASAero has no tube fins; astra's Ribner tube fin keeps its own Mach effect.
        let tube_fins = case["tree"].to_string().contains("\"type\":\"tubefinset\"");
        let added = ra.cna[0].expect("a CNa") > mm.cna[0].expect("a CNa") * (1.0 + 1e-9);
        let (cna0, cp0) = (ra.cna[0].expect("a CNa"), ra.cp[0].expect("a CP"));
        for (i, mach) in mm.machs.iter().enumerate() {
            let mach = mach.expect("a Mach number");
            let (a, b) = (mm.cna[i].expect("a CNa"), ra.cna[i].expect("a CNa"));
            if mach <= 0.9 && !tube_fins {
                let cp = ra.cp[i].expect("a CP");
                assert!(
                    (b - cna0).abs() <= 1e-12 * cna0.abs(),
                    "{id}: CNa at Mach {mach}: {b} against {cna0}"
                );
                assert!(
                    (cp - cp0).abs() <= 1e-12 * cp0.abs().max(1.0),
                    "{id}: CP at Mach {mach}: {cp} against {cp0}"
                );
            } else if mach >= 1.05 {
                assert!(b.is_finite(), "{id}: CNa at Mach {mach}");
                read |= (b - a).abs() > 1e-6 * a.abs();
            }
        }
        lift_added += usize::from(added);
        charts_read += usize::from(read);
        for s in &bridge {
            let at =
                |v: &[Option<f64>]| -> Vec<f64> { v.iter().map(|x| x.expect("a value")).collect() };
            let cd = at(&s.power_off.total);
            let (cna, cp) = (at(&s.cna), at(&s.cp));
            for i in 1..cd.len() {
                let mach = s.machs[i];
                assert!(
                    (cd[i] - cd[i - 1]).abs() <= 2e-3 * cd[i - 1].abs(),
                    "{id}: CD steps from {} to {} at Mach {mach:?}",
                    cd[i - 1],
                    cd[i]
                );
                assert!(
                    (cna[i] - cna[i - 1]).abs() <= 2e-3 * cna[i - 1].abs(),
                    "{id}: CNa steps from {} to {} at Mach {mach:?}",
                    cna[i - 1],
                    cna[i]
                );
                assert!(
                    (cp[i] - cp[i - 1]).abs() <= 2e-3 * length,
                    "{id}: CP steps from {} to {} at Mach {mach:?}",
                    cp[i - 1],
                    cp[i]
                );
            }
        }
    }
    // A nose with body behind it is on almost every design, and every design flies its charts above Mach 1.05.
    assert!(
        lift_added * 2 > designs.len(),
        "Modified Barrowman added lift on only {lift_added} of {} designs",
        designs.len()
    );
    assert!(
        charts_read * 2 > designs.len(),
        "the supersonic charts changed the lift on only {charts_read} of {} designs",
        designs.len()
    );
}

#[test]
fn rasaero_reports_its_static_figures_at_four_degrees() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let tree = &recorded["designs"][0]["tree"];
    let mut d = build_design(tree).expect("a design");
    d.set_aero_model("rasaeroA").expect("the model");
    let info = d.static_info().expect("static info");
    let mut options = recorded["sweep"].clone();
    // RASAero's 4 degrees, 0.0698131111 rad, in degrees.
    options["aoaDeg"] = (0.0698131111f64.to_degrees()).into();
    options["machMin"] = 0.3.into();
    options["machMax"] = 0.3.into();
    let s = d.aero_sweep(&options).expect("a sweep");
    let (cp, cna) = (s.cp[0].expect("a CP"), s.cna[0].expect("a CNa"));
    let (info_cp, info_cna) = (info.cp.expect("a CP"), info.cna.expect("a CNa"));
    assert!(
        (info_cp - cp).abs() <= 1e-12 * cp.abs(),
        "{info_cp} against {cp}"
    );
    assert!(
        (info_cna - cna).abs() <= 1e-12 * cna.abs(),
        "{info_cna} against {cna}"
    );
}

/// The JSON pointer to the nose cone in a design tree.
fn nose_at(v: &Value, at: String) -> Option<String> {
    if v["type"] == "nosecone" {
        return Some(at);
    }
    for key in ["components", "children"] {
        if let Some(list) = v.get(key).and_then(Value::as_array) {
            for (i, c) in list.iter().enumerate() {
                if let Some(p) = nose_at(c, format!("{at}/{key}/{i}")) {
                    return Some(p);
                }
            }
        }
    }
    None
}

/// The nose cone in a design tree.
fn nose(v: &mut Value) -> Option<&mut Value> {
    let at = nose_at(v, String::new())?;
    v.pointer_mut(&at)
}

#[test]
fn a_fully_turbulent_design_and_a_blunt_tip_change_only_the_rasaero_models_drag() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let tree = recorded["designs"][0]["tree"].clone();
    let mut options = recorded["sweep"].clone();
    options["aoaDeg"] = 0.0.into();
    let drag = |tree: &Value, model: &str| -> (Vec<f64>, Vec<f64>) {
        let mut d = build_design(tree).expect("a design");
        d.set_aero_model(model).expect("the model");
        let s = d.aero_sweep(&options).expect("a sweep");
        (
            s.machs.iter().map(|m| m.expect("a Mach")).collect(),
            s.power_off.total.iter().map(|v| v.expect("a CD")).collect(),
        )
    };
    let mut turbulent = tree.clone();
    turbulent["fullyTurbulent"] = true.into();
    let mut blunt = tree.clone();
    let aft = {
        let n = nose(&mut blunt).expect("a nose");
        let aft = n["aftRadius"].as_f64().unwrap_or(0.025);
        n["tipRadius"] = (0.2 * aft).into();
        aft
    };
    for model in ["openrocket", "mmrocket"] {
        assert_eq!(drag(&tree, model), drag(&turbulent, model), "{model}");
        assert_eq!(drag(&tree, model), drag(&blunt, model), "{model}");
    }
    let (machs, sharp) = drag(&tree, "rasaeroA");
    let (_, rough) = drag(&turbulent, "rasaeroA");
    let (_, tipped) = drag(&blunt, "rasaeroA");
    for (i, &mach) in machs.iter().enumerate() {
        assert!(rough[i] > sharp[i], "fully turbulent at Mach {mach}");
        if mach <= 0.9 {
            assert_eq!(tipped[i], sharp[i], "blunt tip at Mach {mach}");
        } else if mach >= 1.05 {
            assert!(tipped[i] > sharp[i], "blunt tip at Mach {mach}");
        }
    }
    // A tip wider than the nose is refused.
    let mut wide = tree.clone();
    nose(&mut wide).expect("a nose")["tipRadius"] = (2.0 * aft).into();
    assert!(build_design(&wide).is_err());
}

#[test]
fn rasaeros_rail_guide_is_an_option_off_by_default() {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let mut tree = recorded["designs"][0]["tree"].clone();
    let tube = tree["components"][0]["children"]
        .as_array_mut()
        .expect("the first stage's parts")
        .iter_mut()
        .find(|c| c["type"] == "bodytube")
        .expect("a body tube");
    let button = json!({
        "type": "railbutton", "id": "button-1", "name": "Rail Guide",
        "position": {"method": "top", "offset": 0.0},
        "outerDiameter": 0.01, "innerDiameter": 0.005, "height": 0.01, "baseHeight": 0.0025,
        "flangeHeight": 0.0025, "screwHeight": 0.0, "instanceCount": 2, "instanceSeparation": 0.1,
        "angleOffset": 0.0
    });
    match tube["children"].as_array_mut() {
        Some(children) => children.push(button),
        None => tube["children"] = json!([button]),
    }
    let mut buttons = recorded["sweep"].clone();
    buttons["aoaDeg"] = 0.0.into();
    let mut guide = buttons.clone();
    guide["railGuide"] = "rasaero".into();
    let mut d = build_design(&tree).expect("a design");
    let drag = |d: &mut Design, options: &Value| -> Vec<f64> {
        let s = d.aero_sweep(options).expect("a sweep");
        s.power_off.total.iter().map(|v| v.expect("a CD")).collect()
    };
    d.set_aero_model("rasaeroA").expect("the model");
    let plain = drag(&mut d, &buttons);
    let with_guide = drag(&mut d, &guide);
    for (b, g) in plain.iter().zip(&with_guide) {
        assert!(
            g > b,
            "RASAero II's rail guide drags more than OpenRocket's buttons: {g} {b}"
        );
    }
    // The option holds for its own call alone: the design is left as it was.
    assert!(!d.aero_models().contains(&"rasaeroRailGuide"));
    assert_eq!(drag(&mut d, &buttons), plain);
    // Only rasaeroA takes it, and nothing but "rasaero" names it.
    let mut unknown = buttons.clone();
    unknown["railGuide"] = "teflon".into();
    assert!(d.aero_sweep(&unknown).is_err());
    d.set_aero_model("mmrocket").expect("the model");
    let refused = d.aero_sweep(&guide).expect_err("refused");
    assert!(
        refused.contains("only with the rasaeroA aero model"),
        "{refused}"
    );
}

/// The highest flight of `mmrocket/aero.json`, its motors in place, on an aero model.
fn highest_flight(model: &str) -> Design {
    let recorded: Value =
        serde_json::from_str(include_str!("mmrocket/aero.json")).expect("the answers");
    let case = recorded["designs"]
        .as_array()
        .expect("designs")
        .iter()
        .filter(|c| c.get("flight").is_some())
        .max_by(|a, b| {
            let top = |c: &Value| {
                c["flight"]["want"]["maxAltitude"]
                    .as_f64()
                    .expect("an apogee")
            };
            top(a).total_cmp(&top(b))
        })
        .expect("a flight");
    let mut d = build_design(&case["tree"]).expect("a design");
    for call in case["flight"]["calls"].as_array().expect("calls") {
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
        let input = MotorInput {
            designation: m["designation"].as_str().unwrap_or("K").to_string(),
            diameter: number("diameter"),
            length: number("length"),
            times: row("times"),
            thrusts: row("thrusts"),
            masses: row("masses"),
            cg_x: number("cgX"),
            ejection_delay: number("ejectionDelay"),
            published_nozzle_exit: None,
        };
        d.set_motor_by_id(mount, &input).expect("a motor");
    }
    d.set_aero_model(model).expect("the model");
    d
}

fn apogee(d: &mut Design, options: &Value) -> f64 {
    let flight = d.flight(options).expect("a flight").expanded();
    flight["summary"]["maxAltitude"]
        .as_f64()
        .expect("an apogee")
}

/// RASAero II's atmosphere flies only on the rasaeroA model. From its own standard pad it is within a few percent of
/// the ISA, so the flight lands close to the standard day's; from a hot pad its thinner air carries the rocket higher.
#[test]
fn rasaeros_atmosphere_flies_only_on_the_rasaero_model() {
    let site = 1143.0;
    let standard = json!({"launchAltitude": site, "windAverage": 0.0, "windStdDeviation": 0.0});
    let mut rasaero = standard.clone();
    rasaero["atmosphere"] = "rasaero".into();
    let mut hot = rasaero.clone();
    hot["temperature"] = 299.8.into();
    let mut d = highest_flight("rasaeroA");
    let (isa, own, warm) = (
        apogee(&mut d, &standard),
        apogee(&mut d, &rasaero),
        apogee(&mut d, &hot),
    );
    assert!(
        (own / isa - 1.0).abs() < 0.01,
        "standard pad: {own} m vs the ISA's {isa} m"
    );
    assert!(warm > own, "a hot pad: {warm} m vs {own} m");
    // With RASAero II's rail guide it flies too; on another model the rail guide is refused.
    let mut guided = rasaero.clone();
    guided["railGuide"] = "rasaero".into();
    assert!(apogee(&mut d, &guided) > 0.0);
    let mut buttons_only = standard.clone();
    buttons_only["railGuide"] = "rasaero".into();
    assert!(highest_flight("mmrocket").flight(&buttons_only).is_err());

    for model in ["openrocket", "mmrocket"] {
        let mut other = highest_flight(model);
        let refused = other.flight(&rasaero).expect_err("refused");
        assert!(
            refused.contains("only with the rasaeroA aero model"),
            "{model}: {refused}"
        );
        // The kernel refuses it too, on a model without the rasaero term sets.
        let plain = other.flight_buffers(&standard).expect("buffers");
        let ours = d.flight_buffers(&rasaero).expect("buffers");
        let answer = astra_kernel::flight(&plain.model, &ours.options);
        let status = u32::from_le_bytes(answer[0..4].try_into().expect("a status"));
        assert_eq!(status, astra_kernel::layout::STATUS_BAD_OPTIONS, "{model}");
    }
    let mut levels = rasaero.clone();
    levels["atmosphereLevels"] =
        json!([{"altitude": site, "temperature": 290.0, "pressure": 88000.0}]);
    assert!(d.flight(&levels).is_err());
    let mut unknown = standard.clone();
    unknown["atmosphere"] = "martian".into();
    assert!(d.flight(&unknown).is_err());
}
