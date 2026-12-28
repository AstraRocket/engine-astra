//! engine-java's goldens: tests/java, written by `npm run goldens` (goldens/src/astra/GoldenMain.java), each design
//! replayed through engine-java's facade on the JVM as the host drives it. engine-java is the reference: the front end
//! is held to its answers, its refusals word for word and its figures to 1e-12 relative, the bar astra meets against
//! OpenRocket everywhere else. Exact matches are counted and reported too.
use astra_kernel::front::aero::sweep::AeroSweep;
use astra_kernel::front::design::{ComponentInfo, Design, MotorInput, build_design};
use serde_json::Value;
use std::path::PathBuf;

/// Relative tolerance against engine-java, with an absolute floor for figures at or near zero.
const REL: f64 = 1e-12;
const ABS: f64 = 1e-15;

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("java")
}

fn read(name: &str) -> Value {
    let path = dir().join(name);
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    serde_json::from_str(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// A number as the capture writes it: a JSON number, or `{"$num": "-0" | "NaN" | "Infinity" | "-Infinity"}`.
fn number(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().expect("a JSON number"),
        Value::Object(o) => match o.get("$num").and_then(Value::as_str) {
            Some("-0") => -0.0,
            Some("NaN") => f64::NAN,
            Some("Infinity") => f64::INFINITY,
            Some("-Infinity") => f64::NEG_INFINITY,
            other => panic!("not a number: {other:?}"),
        },
        other => panic!("not a number: {other}"),
    }
}

fn opt_number(v: &Value) -> Option<f64> {
    (!v.is_null()).then(|| number(v))
}

fn json_or_null(v: Option<&Value>) -> Value {
    v.cloned().unwrap_or(Value::Null)
}

fn numbers(v: &Value) -> Vec<f64> {
    v.as_array()
        .map_or_else(Vec::new, |a| a.iter().map(number).collect())
}

/// A call's arguments as the facade took them: the `$num` forms back to numbers.
fn decode(v: &Value) -> Value {
    match v {
        Value::Object(o) if o.len() == 1 && o.contains_key("$num") => {
            serde_json::Number::from_f64(number(v)).map_or(Value::Null, Value::Number)
        }
        Value::Object(o) => Value::Object(o.iter().map(|(k, v)| (k.clone(), decode(v))).collect()),
        Value::Array(a) => Value::Array(a.iter().map(decode).collect()),
        other => other.clone(),
    }
}

/// Tallies of every figure compared, and apart from them the figures a flight integrates.
#[derive(Default)]
struct Tally {
    figures: usize,
    exact: usize,
    worst: f64,
    worst_at: String,
    flown: Flown,
}

/// A flight's integrated figures: astra's kernel is not OpenRocket's integrator, and differs from it in the last bits,
/// which a flight carries on and a chaotic one (tumbling, gusts, an event landing a step away) spreads far
/// (DIVERGENCE.md). They are counted, not held to the bar; what the front end compiles is: the launch
/// state (every series' first row), and the flight's structure. A batch sample's figures are its flight's summary and
/// expression reductions, counted alike.
#[derive(Default)]
struct Flown {
    figures: usize,
    exact: usize,
    close: usize,
    worst: f64,
    worst_at: String,
    shifted: usize,
}

/// Designs whose flight has no settled event list, and how many of its first events are held all the same: the case and
/// that count. A last-bit change to the input moves the events after them, and drops or adds a TUMBLE, in astra and in
/// engine-java alike (DIVERGENCE.md, "An unstable sustainer has no settled event list").
const UNSETTLED_EVENTS: &[(&str, usize)] = &[("fuzz/1-174", 10)];

struct Check<'a> {
    errs: Vec<String>,
    tally: &'a mut Tally,
    /// Figures go to the flight's tally.
    flying: bool,
    /// UNSETTLED_EVENTS' count for this design, when it is listed.
    settled: Option<usize>,
}

impl Check<'_> {
    /// A flight's integrated figure, counted: a number where engine-java has one, None where it has none.
    fn flown(&mut self, what: &str, got: Option<f64>, want: Option<f64>) {
        let f = &mut self.tally.flown;
        f.figures += 1;
        match (got, want) {
            (None, None) => f.exact += 1,
            (Some(g), Some(w)) if g.to_bits() == w.to_bits() || (g.is_nan() && w.is_nan()) => {
                f.exact += 1
            }
            (Some(g), Some(w)) => {
                let diff = (g - w).abs();
                let rel = diff / g.abs().max(w.abs());
                if diff <= ABS || rel <= REL {
                    f.close += 1;
                }
                if rel > f.worst {
                    f.worst = rel;
                    f.worst_at = what.to_string();
                }
            }
            (g, w) => self.errs.push(format!("{what}: {g:?}, engine-java {w:?}")),
        }
    }

    fn number(&mut self, what: &str, got: Option<f64>, want: &Value) {
        let want = opt_number(want);
        if self.flying {
            return self.flown(what, got, want);
        }
        self.tally.figures += 1;
        match (got, want) {
            (None, None) => self.tally.exact += 1,
            (Some(g), Some(w)) if g.to_bits() == w.to_bits() || (g.is_nan() && w.is_nan()) => {
                self.tally.exact += 1
            }
            (Some(g), Some(w)) => {
                let diff = (g - w).abs();
                let rel = diff / g.abs().max(w.abs());
                if std::env::var_os("ASTRA_SHOW_INEXACT").is_some() {
                    println!("inexact {what}: {g:?}, engine-java {w:?} ({rel:.1e})");
                }
                if rel > self.tally.worst {
                    self.tally.worst = rel;
                    self.tally.worst_at = what.to_string();
                }
                if !(diff <= ABS || rel <= REL) {
                    self.errs.push(format!(
                        "{what}: {g:?}, engine-java {w:?} ({rel:.1e} relative)"
                    ));
                }
            }
            (g, w) => self.errs.push(format!("{what}: {g:?}, engine-java {w:?}")),
        }
    }

    /// An answer against engine-java's `{"ok": ..}` or `{"error": message}`.
    fn answer<T>(
        &mut self,
        what: &str,
        got: Result<T, String>,
        want: &Value,
        ok: impl FnOnce(&mut Self, T, &Value),
    ) {
        match (
            got,
            want.get("ok"),
            want.get("error").and_then(Value::as_str),
        ) {
            (Ok(v), Some(w), _) => ok(self, v, w),
            (Err(m), _, Some(e)) => {
                if m != e {
                    self.errs
                        .push(format!("{what}: refused with {m:?}, engine-java {e:?}"));
                }
            }
            (Ok(_), _, Some(e)) => self
                .errs
                .push(format!("{what}: answered, engine-java refused with {e:?}")),
            (Err(m), _, _) => self
                .errs
                .push(format!("{what}: refused with {m:?}, engine-java answered")),
            (Ok(_), None, None) => self.errs.push(format!("{what}: no engine-java answer")),
        }
    }

    fn series(&mut self, what: &str, got: &[Option<f64>], want: &Value) {
        let want = want.as_array().map_or(&[][..], Vec::as_slice);
        if got.len() != want.len() {
            self.errs.push(format!(
                "{what}: {} values, engine-java {}",
                got.len(),
                want.len()
            ));
        }
        for (i, (g, w)) in got.iter().zip(want).enumerate() {
            self.number(&format!("{what}[{i}]"), *g, w);
        }
    }

    /// engine-java keys the sweep's parts by OpenRocket's UUIDs, astra by the host's ids: they pair by order, name and
    /// type.
    fn sweep(&mut self, g: AeroSweep, w: &Value) {
        self.series("aeroSweep.machs", &g.machs, &w["machs"]);
        if Some(g.has_nozzle) != w["hasNozzle"].as_bool() {
            self.errs
                .push(format!("aeroSweep.hasNozzle: {}", g.has_nozzle));
        }
        self.number(
            "aeroSweep.nonFinite",
            Some(g.non_finite as f64),
            &w["nonFinite"],
        );
        self.series("aeroSweep.cp", &g.cp, &w["cp"]);
        self.series("aeroSweep.cna", &g.cna, &w["cna"]);
        for (key, s) in [("powerOff", &g.power_off), ("powerOn", &g.power_on)] {
            let w = &w[key];
            self.series(&format!("aeroSweep.{key}.total"), &s.total, &w["total"]);
            self.series(
                &format!("aeroSweep.{key}.friction"),
                &s.friction,
                &w["friction"],
            );
            self.series(
                &format!("aeroSweep.{key}.pressure"),
                &s.pressure,
                &w["pressure"],
            );
            self.series(&format!("aeroSweep.{key}.base"), &s.base, &w["base"]);
        }
        let want = w["components"].as_array().map_or(&[][..], Vec::as_slice);
        if g.components.len() != want.len() {
            self.errs.push(format!(
                "aeroSweep.components: {} parts, engine-java {}",
                g.components.len(),
                want.len()
            ));
        }
        for (i, (c, w)) in g.components.iter().zip(want).enumerate() {
            let what = format!("aeroSweep.components[{i}] {}", w["name"]);
            if w["name"].as_str() != Some(c.name.as_str())
                || w["type"].as_str() != Some(c.type_name)
            {
                self.errs
                    .push(format!("{what}: {} {}", c.name, c.type_name));
            }
            self.number(
                &format!("{what}.instances"),
                Some(c.instances as f64),
                &w["instances"],
            );
            for (key, s) in [
                ("cd", &c.cd),
                ("cdInstance", &c.cd_instance),
                ("friction", &c.friction),
                ("pressure", &c.pressure),
                ("base", &c.base),
                ("rollForce", &c.roll_force),
                ("rollDamp", &c.roll_damp),
                ("cna", &c.cna),
                ("cp", &c.cp),
            ] {
                self.series(&format!("{what}.{key}"), s, &w[key]);
            }
        }
    }

    fn info(&mut self, what: &str, got: ComponentInfo, want: &Value) {
        self.number(&format!("{what}.length"), got.length, &want["length"]);
        self.number(&format!("{what}.mass"), got.mass, &want["mass"]);
        self.number(
            &format!("{what}.sectionMass"),
            got.section_mass,
            &want["sectionMass"],
        );
        self.number(&format!("{what}.cgX"), got.cg_x, &want["cgX"]);
        self.number(
            &format!("{what}.positionX"),
            got.position_x,
            &want["positionX"],
        );
        for (key, field) in [
            ("cordLength", got.cord_length),
            ("lineLength", got.line_length),
            ("cd", got.cd),
        ] {
            match (field, want.get(key)) {
                (None, None) => {}
                (Some(g), Some(w)) => self.number(&format!("{what}.{key}"), g, w),
                (g, w) => self
                    .errs
                    .push(format!("{what}.{key}: {g:?}, engine-java {w:?}")),
            }
        }
    }
}

fn motor_input(v: &Value) -> MotorInput {
    let n = |k: &str| {
        v.get(k)
            .map_or(f64::NAN, |x| if x.is_null() { f64::NAN } else { number(x) })
    };
    MotorInput {
        designation: v["designation"].as_str().unwrap_or_default().to_string(),
        diameter: n("diameter"),
        length: n("length"),
        times: numbers(&v["times"]),
        thrusts: numbers(&v["thrusts"]),
        masses: numbers(&v["masses"]),
        cg_x: n("cgX"),
        ejection_delay: n("ejectionDelay"),
        nozzle_exit_diameter: v.get("nozzleExitDiameter").map(number),
        published_nozzle_exit: v.get("publishedNozzleExit").map(number),
        published_nozzle_throat: v.get("publishedNozzleThroat").map(number),
    }
}

/// One recorded setter on the design: Ok(()) or the refusal's message.
fn replay_call(d: &mut Design, call: &[Value]) -> Result<(), String> {
    let name = call[0].as_str().expect("a call name");
    let s = |i: usize| call[i].as_str().unwrap_or_default().to_string();
    let b = |i: usize| call[i].as_bool().unwrap_or(false);
    match name {
        "setMotorById" => d.set_motor_by_id(&s(1), &motor_input(&call[2])),
        "setMotorIgnitionById" => {
            let delay = call.get(3).filter(|v| !v.is_null()).map_or(0.0, number);
            d.set_motor_ignition_by_id(&s(1), &s(2), delay)
        }
        "setStageActiveById" => d.set_stage_active_by_id(&s(1), b(2)),
        "setAeroModel" => d.set_aero_model(&s(1)),
        "setRogersKbf" => {
            d.set_rogers_kbf(b(1));
            Ok(())
        }
        "setSupersonicAero" => {
            d.set_supersonic_aero(b(1));
            Ok(())
        }
        "setStubbyNoseFloor" => {
            d.set_stubby_nose_floor(b(1));
            Ok(())
        }
        other => panic!("unknown call {other}"),
    }
}

/// Replays one design in engine-java's order and returns every difference from it.
fn replay(c: &Value, tally: &mut Tally) -> Vec<String> {
    let mut k = Check {
        errs: Vec::new(),
        tally,
        flying: false,
        settled: c["id"].as_str().and_then(|id| {
            let listed = UNSETTLED_EVENTS.iter().find(|(case, _)| *case == id);
            listed.map(|(_, n)| *n)
        }),
    };
    let mut design = None;
    k.answer(
        "build",
        build_design(&c["input"]["tree"]),
        &c["build"],
        |_, d, _| design = Some(d),
    );
    let Some(mut d) = design else { return k.errs };
    if let Some(unit) = c["input"]["lengthUnit"].as_str() {
        d.set_length_unit(unit);
    }
    for (i, call) in c["calls"].as_array().into_iter().flatten().enumerate() {
        let args: Vec<Value> = call["call"]
            .as_array()
            .expect("call")
            .iter()
            .map(decode)
            .collect();
        let got = replay_call(&mut d, &args);
        k.answer(
            &format!("call {i} {}", args[0]),
            got,
            &call["result"],
            |_, (), _| {},
        );
    }
    let reads = &c["reads"];

    let masses = d.component_masses();
    k.answer(
        "componentMasses",
        Ok(masses),
        &reads["componentMasses"],
        |k, masses, want| {
            let want = want.as_array().expect("componentMasses rows");
            if masses.len() != want.len() {
                k.errs.push(format!(
                    "componentMasses: {} rows, engine-java {}",
                    masses.len(),
                    want.len()
                ));
            }
            // engine-java keys rows by OpenRocket's UUIDs, astra by the host's ids: rows pair by order and name.
            for (i, (g, w)) in masses.iter().zip(want).enumerate() {
                let what = format!("componentMasses[{i}] {}", w["name"]);
                if w["name"].as_str() != Some(g.name.as_str()) {
                    k.errs.push(format!("{what}: name {:?}", g.name));
                }
                k.number(
                    &format!("{what}.eachMass"),
                    Some(g.each_mass),
                    &w["eachMass"],
                );
                k.number(&format!("{what}.mass"), Some(g.mass), &w["mass"]);
                k.number(&format!("{what}.cg"), Some(g.cg), &w["cg"]);
            }
        },
    );

    for (id, want) in reads["componentInfo"].as_object().into_iter().flatten() {
        let what = format!("componentInfo {id}");
        k.answer(&what, d.component_info(id), want, |k, g, w| {
            k.info(&what, g, w)
        });
    }

    k.answer(
        "staticInfo",
        d.static_info(),
        &reads["staticInfo"],
        |k, g, w| {
            for (key, v) in [
                ("length", g.length),
                ("lengthAerodynamic", g.length_aerodynamic),
                ("stabilityPercent", g.stability_percent),
                ("mass", g.mass),
                ("massEmpty", g.mass_empty),
                ("cgEmpty", g.cg_empty),
                ("cg", g.cg),
                ("cp", g.cp),
                ("cna", g.cna),
                ("stabilityCalibers", g.stability_calibers),
                ("refDiameter", g.ref_diameter),
                ("rollInertia", g.roll_inertia),
                ("pitchInertia", g.pitch_inertia),
            ] {
                k.number(&format!("staticInfo.{key}"), v, &w[key]);
            }
            k.number(
                "staticInfo.warnings",
                Some(g.warnings as f64),
                &w["warnings"],
            );
            let texts: Vec<&str> = w["warningTexts"]
                .as_array()
                .map_or_else(Vec::new, |a| a.iter().filter_map(Value::as_str).collect());
            if g.warning_texts != texts {
                k.errs.push(format!(
                    "staticInfo.warningTexts: {:?}, engine-java {texts:?}",
                    g.warning_texts
                ));
            }
        },
    );

    motor_state_at_launch(&mut d, reads, &c["flights"], &mut k);
    motor_timeline_against_flights(&mut d, c, &mut k);

    let figures = d.stage_figures();
    k.answer(
        "stageFigures",
        Ok(figures),
        &reads["stageFigures"],
        |k, figures, want| {
            let want = want.as_array().expect("stageFigures rows");
            if figures.len() != want.len() {
                k.errs.push(format!(
                    "stageFigures: {} rows, engine-java {}",
                    figures.len(),
                    want.len()
                ));
            }
            for (i, (g, w)) in figures.iter().zip(want).enumerate() {
                k.number(&format!("stageFigures[{i}].mass"), g.mass, &w["mass"]);
                k.number(
                    &format!("stageFigures[{i}].stackCg"),
                    g.stack_cg,
                    &w["stackCg"],
                );
            }
        },
    );

    let options = c["input"].get("sweep").map_or(Value::Null, decode);
    k.answer(
        "aeroSweep",
        d.aero_sweep(&options),
        &reads["aeroSweep"],
        |k, g, w| k.sweep(g, w),
    );

    for (i, row) in reads["worstThetaDeg"]
        .as_array()
        .into_iter()
        .flatten()
        .enumerate()
    {
        let at = numbers(&row["at"]);
        let what = format!("worstThetaDeg[{i}]");
        let got = d.worst_theta_deg(at[0], at[1]);
        let aoa = at[1].to_radians();
        let cp = |d: &mut Design, deg: f64| d.aero_forces(at[0], aoa, deg.to_radians());
        // The angle of lowest CP, and the CP there. Where the CP is flat across roll angles, as on a symmetric
        // rocket, the last bit of each angle's CP picks the winner, and astra and engine-java can pick different
        // angles of the same CP: the angle then passes when astra's CP at engine-java's angle equals its own.
        let checked = got.clone().map(|g| {
            let own = cp(&mut d, g);
            let theirs = row["answer"]
                .get("ok")
                .and_then(Value::as_f64)
                .filter(|w| w.to_bits() != g.to_bits())
                .map(|w| cp(&mut d, w));
            (g, own, theirs)
        });
        k.answer(&what, checked, &row["answer"], |k, (g, own, theirs), w| {
            match &own {
                // getWorstCP's starting point, Double.MAX_VALUE, is what it returns when no angle carries a normal
                // force (CNa above MathUtil.EPSILON): astra must find none either.
                Ok(f) if row["cp"].as_f64() == Some(f64::MAX) => {
                    if f.cna > 1e-8 {
                        k.errs.push(format!(
                            "{what}: CNa {} at {g} degrees, engine-java finds no normal force",
                            f.cna
                        ));
                    }
                }
                Ok(f) => k.number(&format!("{what}.cp"), Some(f.cp), &row["cp"]),
                Err(e) => k.errs.push(format!("{what}.cp: {e}")),
            }
            match (own, theirs) {
                (Ok(own), Some(Ok(theirs))) => k.number(
                    &format!("{what} (a tie: astra's CP at engine-java's angle)"),
                    Some(theirs.cp),
                    &serde_json::json!(own.cp),
                ),
                _ => k.number(&what, Some(g), w),
            }
        });
    }

    for (i, row) in reads["aeroForces"]
        .as_array()
        .into_iter()
        .flatten()
        .enumerate()
    {
        let at = numbers(&row["at"]);
        let what = format!("aeroForces[{i}]");
        k.answer(
            &what,
            d.aero_forces(at[0], at[1], at[2]),
            &row["answer"],
            |k, g, w| {
                k.number(&format!("{what}.cp"), Some(g.cp), &w["cp"]);
                k.number(&format!("{what}.cna"), Some(g.cna), &w["cna"]);
                k.number(&format!("{what}.cn"), Some(g.cn), &w["cn"]);
            },
        );
    }

    // The aero table's direct evaluation, on a small grid: the table's interpolation is astra's own, with no
    // engine-java counterpart; what a node holds is the facade calculator's answer at that point.
    let points = reads["aeroPoint"].as_array().cloned().unwrap_or_default();
    if !points.is_empty() {
        let table = d.aero_table(0.1, 0.5);
        for (i, row) in points.iter().enumerate() {
            let at = numbers(&row["at"]);
            let what = format!("aeroPoint[{i}]");
            let got = table
                .as_ref()
                .map_err(Clone::clone)
                .and_then(|t| t.direct(at[0], at[1]));
            k.answer(&what, got, &row["answer"], |k, g, w| {
                k.number(&format!("{what}.cp"), Some(g.cp), &w["cp"]);
                k.number(&format!("{what}.cna"), Some(g.cna), &w["cna"]);
                k.number(&format!("{what}.cn"), Some(g.cn), &w["cn"]);
                k.number(&format!("{what}.cdOff"), Some(g.cd_off), &w["cdOff"]);
                k.number(&format!("{what}.cdOn"), Some(g.cd_on), &w["cdOn"]);
            });
        }
    }

    for (i, row) in reads["aeroSweepProbes"]
        .as_array()
        .into_iter()
        .flatten()
        .enumerate()
    {
        let what = format!("aeroSweepProbes[{i}]");
        k.answer(
            &what,
            d.aero_sweep(&row["options"]),
            &row["answer"],
            |k, g, w| k.sweep(g, w),
        );
    }
    for (i, row) in reads["worstThetaProbes"]
        .as_array()
        .into_iter()
        .flatten()
        .enumerate()
    {
        let at = numbers(&row["at"]);
        let what = format!("worstThetaProbes[{i}]");
        k.answer(
            &what,
            d.worst_theta_deg(at[0], at[1]),
            &row["answer"],
            |k, g, w| k.number(&what, Some(g), w),
        );
    }

    for (i, want) in c["flights"].as_array().into_iter().flatten().enumerate() {
        let options = decode(&c["input"]["flights"][i]);
        let what = format!("flight[{i}]");
        let got = d
            .flight(&options)
            .map(|g| without_astra_only(&mut d, &options, g.expanded()));
        k.answer(&what, got, want, |k, g, w| k.flight(&what, &g, w));
    }

    if let Some(want) = c.get("batch").and_then(Value::as_array) {
        match d.batch(&decode(&c["input"]["batch"])) {
            Err(e) => k
                .errs
                .push(format!("batch: refused with {e:?}, engine-java answered")),
            Ok(got) if got.len() != want.len() => k.errs.push(format!(
                "batch: {} samples, engine-java {}",
                got.len(),
                want.len()
            )),
            Ok(got) => {
                k.flying = true;
                for (i, (g, w)) in got.iter().zip(want).enumerate() {
                    k.batch_sample(&format!("batch[{i}]"), g, w);
                }
                k.flying = false;
                k.errs
                    .extend(batch_against_flights(&mut d, &c["input"]["batch"], &got));
            }
        }
    }
    k.errs
}

/// Each batch sample's figures against the same sample flown alone (`Design::flight` over the base, in summary mode,
/// with the batch's expressions), bit for bit: the batch runner streams the single flight's summary, and the front end
/// compiles the model each sample flies as its flight would. The samples fly in order, as a sample's aeroModel stays
/// set on the design for the samples after it.
fn batch_against_flights(d: &mut Design, request: &Value, got: &[Value]) -> Vec<String> {
    let request = decode(request);
    let mut errs = Vec::new();
    for (i, g) in got.iter().enumerate() {
        let mut o = request["base"].as_object().cloned().unwrap_or_default();
        o.extend(
            request["samples"][i]
                .as_object()
                .cloned()
                .unwrap_or_default(),
        );
        o.insert("series".into(), "summary".into());
        match request["expressions"].as_array() {
            Some(l) if !l.is_empty() => o.insert("expressions".into(), Value::Array(l.clone())),
            _ => o.remove("expressions"),
        };
        let flown = d.flight(&Value::Object(o)).map(|f| f.json);
        let Some(figures) = g["figures"].as_object() else {
            if let Ok(f) = flown {
                errs.push(format!(
                    "batch[{i}]: {g}, flown alone it answers {}",
                    f["summary"]
                ));
            }
            continue;
        };
        let Ok(f) = flown else {
            errs.push(format!("batch[{i}]: answers, flown alone it is refused"));
            continue;
        };
        for (key, v) in figures {
            let (a, b) = (opt_number(v), opt_number(&f["summary"][key]));
            let b = b.filter(|x| x.is_finite());
            if a.map(f64::to_bits) != b.map(f64::to_bits) {
                errs.push(format!("batch[{i}].{key}: {a:?}, flown alone {b:?}"));
            }
        }
    }
    errs
}

/// A sample that switches the aero model flies the model it names, not one an earlier sample compiled (the model's
/// name decides which published nozzle exits fly).
#[test]
fn a_batch_sample_flies_its_own_aero_model() {
    let c = read("cases/ork_public_examples_airstart-timing_ork__0.json");
    let design = || {
        let mut d = build_design(&c["input"]["tree"]).expect("build");
        if let Some(unit) = c["input"]["lengthUnit"].as_str() {
            d.set_length_unit(unit);
        }
        for call in c["calls"].as_array().into_iter().flatten() {
            let args: Vec<Value> = call["call"]
                .as_array()
                .expect("call")
                .iter()
                .map(decode)
                .collect();
            replay_call(&mut d, &args).expect("call");
        }
        d.set_rogers_kbf(true);
        d.set_supersonic_aero(true);
        d.set_stubby_nose_floor(true);
        d
    };
    let request = serde_json::json!({
        "base": {},
        "samples": [{}, {"aeroModel": "mmrocket"}],
        "metrics": ["maxAltitude", "flightTime"],
    });
    let got = design().batch(&request).expect("batch");
    let errs = batch_against_flights(&mut design(), &request, &got);
    assert!(errs.is_empty(), "{errs:?}");
    assert_ne!(got[0], got[1], "the two models fly alike");
}

/// A motor's own exit (desktop's per-motor one) flies on every model and comes before its published one, which only the
/// MMRocket model flies: on MMRocket an own exit flies as a published one of that size would, on OpenRocket's model the
/// published one stays out. engine-java flies no published exits, so its goldens cannot hold this order.
#[test]
fn a_motors_own_exit_comes_before_its_published_one() {
    let c = read("cases/ork_public_examples_two-stage-high-power-rocket_ork__0.json");
    let design = |key: Option<&str>| {
        let mut d = build_design(&c["input"]["tree"]).expect("build");
        for call in c["calls"].as_array().into_iter().flatten() {
            let mut args: Vec<Value> = call["call"]
                .as_array()
                .expect("call")
                .iter()
                .map(decode)
                .collect();
            if let (Some(key), Some("setMotorById")) = (key, args[0].as_str()) {
                args[2][key] = serde_json::json!(0.02);
            }
            replay_call(&mut d, &args).expect("call");
        }
        d
    };
    let fly = |key: Option<&str>| {
        let request = serde_json::json!({
            "base": {},
            "samples": [{"aeroModel": "openrocket"}, {"aeroModel": "mmrocket"}],
            "metrics": ["maxAltitude", "flightTime"],
        });
        design(key).batch(&request).expect("batch")
    };
    let (plain, own, published) = (
        fly(None),
        fly(Some("nozzleExitDiameter")),
        fly(Some("publishedNozzleExit")),
    );
    assert_ne!(
        own[0], plain[0],
        "an own exit does not fly on OpenRocket's model"
    );
    assert_eq!(
        published[0], plain[0],
        "a published exit flies on OpenRocket's model"
    );
    assert_eq!(
        own[1], published[1],
        "on MMRocket an own exit does not fly as a published one"
    );
    assert_ne!(
        own[1], plain[1],
        "on MMRocket an own exit loses to the published one"
    );
}

/// Each mount's stage in the host's tree: its nearest stage or parallel stage, by node id.
fn stages_of(n: &Value, stage: Option<&str>, out: &mut Vec<(String, String)>) {
    let here = match n["type"].as_str() {
        Some("stage" | "parallelstage") => n["id"].as_str(),
        _ => stage,
    };
    if let (Some(id), Some(s)) = (n["id"].as_str(), here) {
        out.push((id.to_string(), s.to_string()));
    }
    for key in ["components", "children"] {
        for ch in n[key].as_array().into_iter().flatten() {
            stages_of(ch, here, out);
        }
    }
}

/// motorTimeline against the motor events engine-java's flights record: each mount's IGNITION and BURNOUT, and each
/// EJECTION_CHARGE (named by its stage) against the ejection of a motor in that stage. Ignition and burnout are held to
/// the bar: the flight lands on them, at most a bit past where the timeline does. The flight records an ejection at
/// the step that reaches it, so the timeline's is only held to come no later, and counted with the flights' figures.
/// A flight can also end before a motor event, which it then does not record.
fn motor_timeline_against_flights(d: &mut Design, c: &Value, k: &mut Check) {
    let flown: Vec<&Value> = c["flights"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|f| f.get("ok"))
        .collect();
    if flown.is_empty() {
        return;
    }
    let timeline = match d.motor_timeline() {
        Ok(t) => t,
        Err(e) => {
            k.errs.push(format!(
                "motorTimeline: refused with {e:?}, engine-java flew"
            ));
            return;
        }
    };
    let mut stage_of = Vec::new();
    stages_of(&c["input"]["tree"], None, &mut stage_of);
    let stage = |id: &str| {
        stage_of
            .iter()
            .find(|(c, _)| c == id)
            .map(|(_, s)| s.as_str())
    };
    for (i, ok) in flown.iter().enumerate() {
        let mut seen = Vec::new();
        let lists = std::iter::once(&ok["events"]).chain(
            ok["branches"]
                .as_array()
                .into_iter()
                .flatten()
                .map(|b| &b["events"]),
        );
        for e in lists.flat_map(|l| l.as_array().into_iter().flatten()) {
            let (Some(kind), Some(id)) = (e["type"].as_str(), e["sourceId"].as_str()) else {
                continue;
            };
            if !matches!(kind, "IGNITION" | "BURNOUT" | "EJECTION_CHARGE") {
                continue;
            }
            let want = number(&e["time"]);
            if seen.contains(&(kind, id, want.to_bits())) {
                continue;
            }
            seen.push((kind, id, want.to_bits()));
            let what = format!("motorTimeline flight[{i}] {kind} {id}");
            let got = if kind == "EJECTION_CHARGE" {
                // The ejection of a motor in that stage nearest the event.
                timeline
                    .iter()
                    .filter(|m| stage(&m.who.mount_id) == Some(id))
                    .map(|m| m.timeline.ejection)
                    .min_by(|a, b| (a - want).abs().total_cmp(&(b - want).abs()))
            } else {
                timeline.iter().find(|m| m.who.mount_id == id).map(|m| {
                    if kind == "IGNITION" {
                        m.timeline.ignition
                    } else {
                        m.timeline.burnout
                    }
                })
            };
            match got {
                // The flight records an ejection at the step that reaches it, never before it.
                Some(g) if kind == "EJECTION_CHARGE" => {
                    if g > want && (g - want) / want.abs() > 1e-12 {
                        k.errs
                            .push(format!("{what}: {g:?}, after engine-java's {want:?}"));
                    }
                    k.flown(&what, Some(g), Some(want));
                }
                Some(g) => k.number(&what, Some(g), &e["time"]),
                None => k.errs.push(format!("{what}: no motor in astra's timeline")),
            }
        }
    }
}

/// motorState at launch against what OpenRocket shows of the launch rocket: the kernel's rocket (the structure plus the
/// motors at motor time 0, added as the simulation adds them) carries staticInfo's mass and CG, and each designation's
/// placements make componentMasses' motor row (the rows with no key). Its inertias are the simulation's, which
/// staticInfo's need not be (its launch calculation sums every body at once, and can differ by percents), so they are
/// held to a flight's first row of Ir and Il where engine-java records them for the launch rocket. All held to the
/// bar.
fn motor_state_at_launch(d: &mut Design, reads: &Value, flights: &Value, k: &mut Check) {
    use astra_kernel::front::design::STANDARD_PRESSURE;
    use astra_kernel::front::math::Coord;
    let (Some(info), Some(masses)) = (
        reads["staticInfo"].get("ok"),
        reads["componentMasses"].get("ok").and_then(Value::as_array),
    ) else {
        return;
    };
    let state = match d.motor_state(0.0, STANDARD_PRESSURE) {
        Ok(s) => s,
        Err(e) => {
            k.errs.push(format!(
                "motorState(0): refused with {e:?}, engine-java answered staticInfo"
            ));
            return;
        }
    };
    let t = &state.totals;
    k.number("motorState(0).mass", Some(t.mass), &info["mass"]);
    k.number("motorState(0).cg", Some(t.x), &info["cg"]);
    let launch_row = |key: &str| {
        // A flight whose first row is the launch rocket: a stage that separates at launch is gone before it.
        flights.as_array().into_iter().flatten().find_map(|f| {
            let columns = &f["ok"]["series"]["columns"];
            let first = |k: &str| {
                columns[k]["rows"]
                    .as_array()
                    .and_then(|r| r.first())
                    .cloned()
            };
            (first("mass").as_ref() == Some(&info["mass"]))
                .then(|| first(key))
                .flatten()
        })
    };
    for (what, got, key) in [("ixx", t.ixx, "Ir"), ("iyy", t.iyy, "Il")] {
        if let Some(want) = launch_row(key) {
            k.number(&format!("motorState(0).{what}"), Some(got), &want);
        }
    }
    // Each designation's placements averaged, as componentMasses gives one row per designation.
    let mut rows: Vec<(String, f64, Coord)> = Vec::new();
    for p in &state.placements {
        let motor = &state.motors[p.motor];
        let cm = Coord {
            x: p.row.x,
            y: p.row.y,
            z: p.row.z,
            w: p.row.mass,
        };
        match rows.iter_mut().find(|r| r.0 == motor.who.designation) {
            Some(r) => r.2 = r.2.average(Some(&cm)),
            None => rows.push((motor.who.designation.clone(), motor.row.each_mass, cm)),
        }
    }
    let want: Vec<&Value> = masses.iter().skip(1).filter(|m| m["key"] == "").collect();
    let mut gn: Vec<&str> = rows.iter().map(|r| r.0.as_str()).collect();
    let mut wn: Vec<&str> = want.iter().filter_map(|m| m["name"].as_str()).collect();
    gn.sort_unstable();
    wn.sort_unstable();
    if gn != wn {
        k.errs.push(format!(
            "motorState(0) motor rows: {gn:?}, engine-java componentMasses {wn:?}"
        ));
        return;
    }
    for w in want {
        let name = w["name"].as_str().unwrap_or_default();
        let (_, each, cm) = rows.iter().find(|r| r.0 == name).expect("named above");
        k.number(
            &format!("motorState(0) {name} eachMass"),
            Some(*each),
            &w["eachMass"],
        );
        k.number(
            &format!("motorState(0) {name} mass"),
            Some(cm.w),
            &w["mass"],
        );
        k.number(&format!("motorState(0) {name} cg"), Some(cm.x), &w["cg"]);
    }
}

/// A flight without what astra adds and OpenRocket never raises (DIVERGENCE.md): the SEPARATION_UNDER_THRUST warning
/// and its SIM_WARN event, found by the warning's row in the kernel's own answer.
fn without_astra_only(d: &mut Design, options: &Value, mut got: Value) -> Value {
    use astra_kernel::front::sim::result::read_flight;
    use astra_kernel::layout::{EVENT_SIM_WARN, WARN_SEPARATION_UNDER_THRUST};
    let b = d.flight_buffers(options).expect("flown above");
    let Ok(out) = read_flight(&astra_kernel::flight(&b.model, &b.options)) else {
        return got;
    };
    let Some(row) = out
        .warnings
        .iter()
        .position(|w| w.kind == WARN_SEPARATION_UNDER_THRUST)
    else {
        return got;
    };
    for list in ["warnings", "warningTexts"] {
        if let Some(l) = got[list].as_array_mut() {
            l.retain(|w| {
                w["key"] != "SEPARATION_UNDER_THRUST" && *w != "[Warning.SEPARATION_UNDER_THRUST]"
            });
        }
    }
    for (b, branch) in out.branches.iter().enumerate() {
        let Some(at) = branch
            .events
            .iter()
            .position(|e| e.kind == EVENT_SIM_WARN && e.index as usize == row)
        else {
            continue;
        };
        if b == 0 {
            got["events"].as_array_mut().map(|l| l.remove(at));
        }
        if let Some(l) = got["branches"][b]["events"].as_array_mut() {
            l.remove(at);
        }
    }
    got
}

impl Check<'_> {
    /// Two JSON values that must be equal as they are: names, keys, texts.
    fn same(&mut self, what: &str, got: &Value, want: &Value) {
        if got != want {
            self.errs.push(format!("{what}: {got}, engine-java {want}"));
        }
    }

    fn events(&mut self, what: &str, got: &Value, want: &Value) {
        let (mut g, mut w) = (
            got.as_array().cloned().unwrap_or_default(),
            want.as_array().cloned().unwrap_or_default(),
        );
        if let Some(n) = self.settled {
            g.truncate(n);
            w.truncate(n);
        }
        if g.len() != w.len() {
            let names = |l: &[Value]| {
                l.iter()
                    .map(|e| format!("{}@{}", e["type"], e["time"]))
                    .collect::<Vec<_>>()
            };
            self.errs.push(format!(
                "{what}: {:?}, engine-java {:?}",
                names(&g),
                names(&w)
            ));
            return;
        }
        for (j, (ge, we)) in g.iter().zip(&w).enumerate() {
            for key in ["type", "source", "sourceId"] {
                self.same(&format!("{what}[{j}].{key}"), &ge[key], &we[key]);
            }
            self.number(
                &format!("{what}[{j}].time"),
                opt_number(&ge["time"]),
                &we["time"],
            );
        }
    }

    /// A series against engine-java's thinned one: the same keys, each the same length, and the rows it kept.
    fn flight_series(&mut self, what: &str, got: &Value, want: &Value) {
        let stride = want["stride"].as_f64().expect("a stride") as usize;
        let columns = want["columns"].as_object().expect("columns");
        let got = got.as_object().cloned().unwrap_or_default();
        let mut gk: Vec<&String> = got.keys().collect();
        let mut wk: Vec<&String> = columns.keys().collect();
        gk.sort();
        wk.sort();
        if gk != wk {
            self.errs
                .push(format!("{what} keys: {gk:?}, engine-java {wk:?}"));
        }
        for (key, column) in columns {
            let Some(g) = got.get(key).and_then(Value::as_array) else {
                continue;
            };
            let length = column["length"].as_f64().expect("a length") as usize;
            let rows = column["rows"].as_array().expect("rows");
            // The launch state is the compiled model's: held to the bar.
            if let (Some(g0), Some(w0)) = (g.first(), rows.first()) {
                self.flying = false;
                self.number(&format!("{what}.{key}[0]"), opt_number(g0), w0);
            }
            if g.is_empty() != (length == 0) {
                self.errs.push(format!(
                    "{what}.{key}: {} rows, engine-java {length}",
                    g.len()
                ));
            }
            self.flying = true;
            // An event a step away moves every point after it.
            if g.len() != length {
                self.tally.flown.shifted += 1;
                continue;
            }
            let mut kept: Vec<usize> = (0..length).step_by(stride).collect();
            if length > 0 && !(length - 1).is_multiple_of(stride) {
                kept.push(length - 1);
            }
            for (r, w) in kept.iter().zip(rows).skip(1) {
                self.number(&format!("{what}.{key}[{r}]"), opt_number(&g[*r]), w);
            }
        }
    }

    /// One batch sample's BatchSummary: its error word for word, or the same figure keys and expression count, the
    /// figures counted as a flight's.
    fn batch_sample(&mut self, what: &str, got: &Value, want: &Value) {
        match (got.get("error"), want.get("error")) {
            (None, None) => {}
            (g, w) => {
                return self.same(&format!("{what}.error"), &json_or_null(g), &json_or_null(w));
            }
        }
        let keys = |v: &Value| {
            let mut k: Vec<String> = v
                .as_object()
                .into_iter()
                .flatten()
                .map(|(k, _)| k.clone())
                .collect();
            k.sort();
            k
        };
        let (gk, wk) = (keys(&got["figures"]), keys(&want["figures"]));
        if gk != wk {
            self.errs
                .push(format!("{what}.figures keys: {gk:?}, engine-java {wk:?}"));
        }
        for key in &wk {
            self.number(
                &format!("{what}.figures.{key}"),
                opt_number(&got["figures"][key]),
                &want["figures"][key],
            );
        }
        let (ge, we) = (
            got["expressions"].as_array().cloned(),
            want["expressions"].as_array().cloned(),
        );
        match (ge, we) {
            (None, None) => {}
            (Some(g), Some(w)) if g.len() == w.len() => {
                for (j, (g, w)) in g.iter().zip(&w).enumerate() {
                    self.number(&format!("{what}.expressions[{j}]"), opt_number(g), w);
                }
            }
            (g, w) => self
                .errs
                .push(format!("{what}.expressions: {g:?}, engine-java {w:?}")),
        }
    }

    /// simulateJson's FlightResult: the summary, the warnings, the first branch's events and series, every branch.
    fn flight(&mut self, what: &str, got: &Value, want: &Value) {
        self.flying = true;
        self.flight_answer(what, got, want);
        self.flying = false;
    }

    /// The warnings and their texts, entry for entry: key, priority and sources exact, and each text exact but for
    /// the one figure a flight integrates (the largest angle of attack, a deployment speed), which is counted.
    fn flight_warnings(&mut self, what: &str, got: &Value, want: &Value) {
        const FIGURED: [&str; 4] = [
            "LargeAOA",
            "HighSpeedDeployment",
            "RECOVERY_MAIN_HIGH_SPEED",
            "RECOVERY_MAIN_LOW_SPEED",
        ];
        let (gw, ww) = (
            got["warnings"].as_array().cloned().unwrap_or_default(),
            want["warnings"].as_array().cloned().unwrap_or_default(),
        );
        if gw.len() != ww.len() {
            self.same(
                &format!("{what}.warnings"),
                &got["warnings"],
                &want["warnings"],
            );
            return;
        }
        for (i, (g, w)) in gw.iter().zip(&ww).enumerate() {
            let at = format!("{what}.warnings[{i}]");
            for key in ["key", "priority", "sourceIds"] {
                self.same(&format!("{at}.{key}"), &g[key], &w[key]);
            }
            let figured = FIGURED.iter().any(|k| w["key"] == *k);
            self.warning_text(
                &format!("{at}.message"),
                &g["message"],
                &w["message"],
                figured,
            );
            self.warning_text(
                &format!("{what}.warningTexts[{i}]"),
                &got["warningTexts"][i],
                &want["warningTexts"][i],
                figured,
            );
        }
        let count = |v: &Value| v.as_array().map_or(0, Vec::len);
        if count(&got["warningTexts"]) != count(&want["warningTexts"]) {
            self.same(
                &format!("{what}.warningTexts"),
                &got["warningTexts"],
                &want["warningTexts"],
            );
        }
    }

    /// A warning's text; one with a flown figure may differ in that figure alone, the first number after its
    /// bracketed key.
    fn warning_text(&mut self, what: &str, got: &Value, want: &Value, figured: bool) {
        fn masked(s: &str) -> String {
            let Some(start) = s.find(']') else {
                return s.to_string();
            };
            let rest = &s[start..];
            let Some(from) = rest.find(|c: char| c.is_ascii_digit()) else {
                return s.to_string();
            };
            let to = rest[from..]
                .find(|c: char| !(c.is_ascii_digit() || c == '.'))
                .map_or(rest.len(), |n| from + n);
            format!("{}{}#{}", &s[..start], &rest[..from], &rest[to..])
        }
        if figured
            && got != want
            && let (Some(g), Some(w)) = (got.as_str(), want.as_str())
            && masked(g) == masked(w)
        {
            self.tally.flown.figures += 1;
            return;
        }
        self.same(what, got, want);
    }

    fn flight_answer(&mut self, what: &str, got: &Value, want: &Value) {
        let summary = want["summary"].as_object().expect("summary");
        let gs = got["summary"].as_object().cloned().unwrap_or_default();
        let mut gk: Vec<&String> = gs.keys().collect();
        let mut wk: Vec<&String> = summary.keys().collect();
        gk.sort();
        wk.sort();
        if gk != wk {
            self.errs
                .push(format!("{what}.summary keys: {gk:?}, engine-java {wk:?}"));
        }
        for (key, w) in summary {
            self.number(
                &format!("{what}.summary.{key}"),
                opt_number(&got["summary"][key]),
                w,
            );
        }
        self.flight_warnings(what, got, want);
        self.events(&format!("{what}.events"), &got["events"], &want["events"]);
        self.flight_series(&format!("{what}.series"), &got["series"], &want["series"]);
        let (gb, wb) = (
            got["branches"].as_array().cloned().unwrap_or_default(),
            want["branches"].as_array().cloned().unwrap_or_default(),
        );
        if gb.len() != wb.len() {
            self.errs.push(format!(
                "{what}.branches: {}, engine-java {}",
                gb.len(),
                wb.len()
            ));
            return;
        }
        for (j, (g, w)) in gb.iter().zip(&wb).enumerate() {
            let at = format!("{what}.branches[{j}]");
            self.same(&format!("{at}.name"), &g["name"], &w["name"]);
            self.events(&format!("{at}.events"), &g["events"], &w["events"]);
            self.flight_series(&format!("{at}.series"), &g["series"], &w["series"]);
        }
    }
}

#[test]
fn front_end_matches_engine_java() {
    let index = read("index.json");
    let mut tally = Tally::default();
    let mut failed = Vec::new();
    let cases = index["cases"].as_array().expect("cases");
    for case in cases {
        let file = case["file"].as_str().expect("file");
        let c = read(file);
        let errs =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| replay(&c, &mut tally)))
                .unwrap_or_else(|p| {
                    let msg = p
                        .downcast_ref::<String>()
                        .cloned()
                        .or_else(|| p.downcast_ref::<&str>().map(|s| (*s).to_string()));
                    vec![format!("panicked: {msg:?}")]
                });
        if !errs.is_empty() {
            failed.push((file.to_string(), errs));
        }
    }
    let summary = format!(
        "{} designs against engine-java ({}): {} of {} figures exact, worst {:.1e} relative at {}",
        cases.len(),
        index["jvm"].as_str().unwrap_or("?"),
        tally.exact,
        tally.figures,
        tally.worst,
        tally.worst_at
    );
    println!("{summary}");
    let f = &tally.flown;
    println!(
        "flights' and batch samples' integrated figures, counted apart: {} of {}, exact, {} more within the bar, worst {:.1e} relative \
         at {}; {} series moved by an event a step away",
        f.exact, f.figures, f.close, f.worst, f.worst_at, f.shifted
    );
    // The integrated figures only tighten: a front-end input that acts after launch (a delay, a recovery device's CD
    // or area, the tumble and damping geometry, the thrust curve) and is a little off moves thousands of them. The
    // kernel's math is deterministic across hosts (its flight goldens hold native and WASM to the same bytes), so
    // these are today's counts, raised when a change gains.
    const FLOWN_EXACT: usize = 920_616;
    const FLOWN_WITHIN: usize = 1_266_156;
    const FLOWN_SHIFTED: usize = 3_076;
    if f.exact < FLOWN_EXACT || f.exact + f.close < FLOWN_WITHIN || f.shifted > FLOWN_SHIFTED {
        failed.push((
            "flights' integrated figures".to_string(),
            vec![format!(
                "{} exact (floor {FLOWN_EXACT}), {} within the bar (floor {FLOWN_WITHIN}), {} series shifted \
                 (ceiling {FLOWN_SHIFTED})",
                f.exact,
                f.exact + f.close,
                f.shifted
            )],
        ));
    } else if f.exact > FLOWN_EXACT || f.exact + f.close > FLOWN_WITHIN || f.shifted < FLOWN_SHIFTED
    {
        println!(
            "the flights gained: raise FLOWN_EXACT, FLOWN_WITHIN and lower FLOWN_SHIFTED to today's counts"
        );
    }
    if !failed.is_empty() {
        let mut text = format!(
            "{summary}\n{} of {} designs differ\n",
            failed.len(),
            cases.len()
        );
        // GOLDEN_CASE names one case whose every difference is listed.
        let whole = std::env::var("GOLDEN_CASE").ok();
        for (file, errs) in &failed {
            text.push_str(&format!("{file}: {} differences\n", errs.len()));
            let shown = match &whole {
                Some(w) if file.contains(w.as_str()) => errs.len(),
                _ => 4,
            };
            for e in errs.iter().take(shown) {
                text.push_str(&format!("    {e}\n"));
            }
        }
        panic!("{text}");
    }
}

/// The facade's free reads on designs/helpers.json's inputs: checkExpressions, getMotorStatistics,
/// getMotorSimilarity and setLengthUnit, each answer at its input's index in tests/java/helpers.json.
#[test]
fn helpers_match_engine_java() {
    use astra_kernel::front::aero::units::is_length_unit;
    use astra_kernel::front::expressions::check::{ExpressionSpec, check_expressions};
    use astra_kernel::front::sim::motor_curve::{motor_similarity, motor_statistics};

    let inputs: Value = {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/designs/helpers.json");
        serde_json::from_str(&std::fs::read_to_string(path).expect("helpers inputs"))
            .expect("helpers JSON")
    };
    let want = read("helpers.json");
    let mut tally = Tally::default();
    let mut k = Check {
        errs: Vec::new(),
        tally: &mut tally,
        flying: false,
        settled: None,
    };

    let lists = inputs["checkExpressions"]
        .as_array()
        .expect("checkExpressions");
    for (i, list) in lists.iter().enumerate() {
        let specs: Vec<ExpressionSpec> = list
            .as_array()
            .expect("a list")
            .iter()
            .map(|e| ExpressionSpec {
                symbol: e["symbol"].as_str().unwrap_or("").to_string(),
                expression: e["expression"].as_str().unwrap_or("").to_string(),
            })
            .collect();
        let got: Vec<Value> = check_expressions(&specs)
            .iter()
            .map(|f| {
                serde_json::json!({
                    "symbol": f.symbol.map(|c| c.code()),
                    "expression": f.expression.map(|c| c.code()),
                })
            })
            .collect();
        let w = &want["checkExpressions"][i]["ok"]["faults"];
        if Value::Array(got.clone()) != *w {
            k.errs
                .push(format!("checkExpressions[{i}]: {got:?}, engine-java {w}"));
        }
    }

    let curves: Vec<(Vec<f64>, Vec<f64>)> = inputs["motorStatistics"]
        .as_array()
        .expect("motorStatistics")
        .iter()
        .map(|c| {
            let points = c.as_array().expect("points");
            (
                points.iter().map(|p| number(&p[0])).collect(),
                points.iter().map(|p| number(&p[1])).collect(),
            )
        })
        .collect();
    for (i, (times, thrusts)) in curves.iter().enumerate() {
        let what = format!("motorStatistics[{i}]");
        k.answer(
            &what,
            motor_statistics(times, thrusts),
            &want["motorStatistics"][i],
            |k, s, w| {
                k.number(&format!("{what}.burnTime"), s.burn_time, &w["burnTime"]);
                k.number(
                    &format!("{what}.averageThrust"),
                    s.average_thrust,
                    &w["averageThrust"],
                );
                k.number(&format!("{what}.maxThrust"), s.max_thrust, &w["maxThrust"]);
                k.number(
                    &format!("{what}.totalImpulse"),
                    s.total_impulse,
                    &w["totalImpulse"],
                );
            },
        );
    }

    for (i, pair) in inputs["motorSimilarity"]
        .as_array()
        .expect("motorSimilarity")
        .iter()
        .enumerate()
    {
        let (a, b) = (
            &curves[pair["a"].as_u64().unwrap() as usize],
            &curves[pair["b"].as_u64().unwrap() as usize],
        );
        let what = format!("motorSimilarity[{i}]");
        k.answer(
            &what,
            motor_similarity(&a.0, &a.1, &b.0, &b.1),
            &want["motorSimilarity"][i],
            |k, v, w| k.number(&what, Some(v), w),
        );
    }

    for (i, symbol) in inputs["isLengthUnit"]
        .as_array()
        .expect("isLengthUnit")
        .iter()
        .enumerate()
    {
        let symbol = symbol.as_str().expect("a symbol");
        for from in ["cm", "m"] {
            let got = if is_length_unit(symbol) { symbol } else { from };
            let w = want["setLengthUnit"][i][from].as_str().expect("a unit");
            if got != w {
                k.errs.push(format!(
                    "setLengthUnit({symbol:?}) from {from}: {got}, engine-java {w}"
                ));
            }
        }
    }

    let errs = k.errs;
    println!(
        "helpers against engine-java: {} expression lists, {} of {} figures exact, worst {:.1e} relative at {}",
        lists.len(),
        tally.exact,
        tally.figures,
        tally.worst,
        tally.worst_at
    );
    assert!(
        errs.is_empty(),
        "{} differences:\n{}",
        errs.len(),
        errs.join("\n")
    );
}
