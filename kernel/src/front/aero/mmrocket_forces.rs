//! The MMRocket model's forces on a turning rocket held to mmrocket-sim's own answers (tests/mmrocket/aero.json):
//! CN, Cm, roll, and the pitch and yaw damping moments, which no sweep gives.
use super::compile::compile_aero_with;
use crate::aero::conditions::Conditions;
use crate::aero::damping::{DampingBody, damping_moments};
use crate::aero::models::Term;
use crate::aero::{PartForces, non_axial_into};
use crate::front::design::{build_design, reference_length};
use crate::front::tree::SELECTED;
use crate::sim::motor::MotorModel;
use serde_json::Value;

/// Relative, just above the largest difference between the engines that is not the model's (1.1e-6).
const LIMIT: f64 = 2e-6;
/// A coefficient smaller than this is held to LIMIT of this.
const FLOOR: f64 = 1e-6;
const NAMES: [&str; 7] = [
    "CN",
    "Cm",
    "roll",
    "roll forcing",
    "roll damping",
    "pitch damping",
    "yaw damping",
];

fn numbers(v: &Value) -> Vec<f64> {
    let row = v.as_array().expect("a row").iter();
    row.map(|x| x.as_f64().expect("a number")).collect()
}

/// The figures a design is known to differ on (goldens/mmrocket-exceptions.json), each with the most it does.
fn known_differences(recorded: &Value, id: &Value) -> Vec<(String, f64)> {
    let mut known = Vec::new();
    for e in recorded["exceptions"].as_array().expect("exceptions") {
        if e["designs"].as_array().expect("designs").contains(id) {
            for figure in e["figures"].as_array().expect("figures") {
                known.push((figure.as_str().expect("a figure").to_string(), 0.0));
            }
        }
    }
    known
}

#[test]
fn forces_on_a_turning_rocket_match_mmrocket_sim() {
    let text = include_str!("../../../tests/mmrocket/aero.json");
    let recorded: Value = serde_json::from_str(text).expect("the answers");
    let machs = numbers(&recorded["turning"]["machs"]);
    let turns = recorded["turning"]["turns"].as_array().expect("turns");
    let designs = recorded["designs"].as_array().expect("designs");
    let mut failed = Vec::new();
    for case in designs {
        let mut d = build_design(&case["tree"]).expect("a design");
        d.set_aero_model("mmrocket").expect("the model");
        let models = d.aero_models();
        let ref_length = reference_length(&mut d.tree, SELECTED);
        let compiled = compile_aero_with(&mut d.tree, ref_length, &models, 0.0, true, None)
            .expect("a compiled design");
        let model = crate::read_model(&compiled.model).expect("a model");
        let motors = MotorModel::read(&model, &compiled.model).expect("the damping fins");
        let body = DampingBody::of(&model.header);
        let center = case["turned"]["center"].as_f64().expect("a center");
        let mut parts = vec![PartForces::default(); model.parts.len()];
        let mut known = known_differences(&recorded, &case["id"]);
        let mut most = (0.0, String::new());
        for (t, turn) in turns.iter().enumerate() {
            let turn = numbers(turn);
            for (m, &mach) in machs.iter().enumerate() {
                let mut c =
                    Conditions::new(model.header.reference_length, model.header.reference_area);
                c.set_mach(mach);
                c.set_aoa(turn[0]);
                c.set_pitch_rate(turn[1]);
                c.set_yaw_rate(turn[2]);
                c.set_roll_rate(turn[3]);
                let f = non_axial_into(&model, &c, &mut parts, None);
                let linear = model.models.replaces(Term::PitchYawDamping);
                let linear = linear.then_some(&f.cna_moments);
                let (pitch, yaw) =
                    damping_moments(&body, &motors.damping_fins, &c, f.cm, f.cn, center, linear);
                let got = [
                    f.cn,
                    f.cm - pitch,
                    f.croll,
                    f.roll_force,
                    f.roll_damp,
                    pitch,
                    yaw,
                ];
                let want = numbers(&case["turned"]["forces"][t][m]);
                assert_eq!(got.len(), want.len());
                // Roll is its forcing less its damping, which can all but cancel: held against the forcing's size.
                let forcing = want[3].abs();
                for ((name, g), w) in NAMES.iter().zip(got).zip(want) {
                    let least = if *name == "roll" { forcing } else { 0.0 };
                    let off = (g - w).abs() / w.abs().max(least).max(FLOOR);
                    let off = if off.is_nan() { f64::INFINITY } else { off };
                    if let Some(k) = known.iter_mut().find(|k| k.0 == *name) {
                        k.1 = off.max(k.1);
                    } else if off > most.0 {
                        let at = format!("{name} at Mach {mach}, turn {t}");
                        most = (off, format!("{at}: {g}, mmrocket-sim {w}"));
                    }
                }
            }
        }
        for (figure, _) in known.iter().filter(|k| k.1 <= LIMIT) {
            failed.push(format!(
                "{}: now matches on {figure}; take its exception out of goldens/mmrocket-exceptions.json",
                case["id"]
            ));
        }
        if most.0 > LIMIT {
            failed.push(format!(
                "{}: {} ({:.1e} relative)",
                case["id"], most.1, most.0
            ));
        }
    }
    assert!(
        failed.is_empty(),
        "{} failures over {} designs held to mmrocket-sim:\n{}",
        failed.len(),
        designs.len(),
        failed.join("\n")
    );
}
