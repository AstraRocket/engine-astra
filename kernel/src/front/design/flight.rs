//! The design's flight: the options read and written for the kernel, one model per set of active stages the flight can
//! reach compiled on a copy of the rocket (OpenRocket flies a copy, so the design is left as it was), the kernel's
//! flight and the rail exit probe's, and the answer shaped as OpenRocketEngine.simulateJson's FlightResult.
use super::{Design, reference_length};
use crate::front::aero::compile::{FlightModelSetup, compile_aero_with};
use crate::front::aero::warnings::FlightWarningList;
use crate::front::sim::extend::HostExtension;
use crate::front::sim::motors::CompiledMotors;
use crate::front::sim::observe::HostObserver;
use crate::front::sim::result::{
    EventSource, FlightSources, FlightStopped, ListedWarning, ShapedFlight, failure_message,
    read_flight, shape_flight,
};
use crate::front::sim::rules::RuleTargets;
use crate::front::sim::setup::{FlightSetup, flight_setup, opt};
use crate::front::tree::{Id, SELECTED, Tree};
use crate::layout::MassBody;
use crate::sim::extension::extend;
use crate::sim::observer::observe;
use serde_json::Value;

/// Every set of active stages a flight can reach, as flags by stage number, the launch configuration's first. A stage
/// that can separate (not the sustainer, active, below an active stage, its separation event not NEVER) splits a set
/// into the stages above it, which fly on (clearStagesBelow), and itself with the stages below (clearStagesAbove).
fn stage_sets(t: &mut Tree) -> Vec<Vec<bool>> {
    let stages = t.get_stages();
    let launch: Vec<bool> = stages
        .iter()
        .map(|&s| {
            let n = t.stage_number(s);
            t.is_stage_active(SELECTED, n)
        })
        .collect();
    let mut sets = vec![launch.clone()];
    let mut seen = vec![launch];
    let mut i = 0;
    while i < sets.len() {
        let set = sets[i].clone();
        for k in 1..stages.len() {
            if !set[k] || !set[k - 1] || t.stage_data(stages[k]).separation_event == "never" {
                continue;
            }
            let above: Vec<bool> = set.iter().enumerate().map(|(j, &a)| a && j < k).collect();
            let below: Vec<bool> = set.iter().enumerate().map(|(j, &a)| a && j >= k).collect();
            for next in [above, below] {
                if seen.contains(&next) {
                    continue;
                }
                seen.push(next.clone());
                sets.push(next);
            }
        }
        i += 1;
    }
    sets
}

/// What the front end hands the kernel for a flight.
pub struct FlightBuffers {
    pub model: Vec<u8>,
    pub options: Vec<u8>,
    /// The rail exit probe's flight options, when asked for.
    pub probe: Option<Vec<u8>>,
}

/// The flight's model buffer over the stage sets, and who its rows name.
#[derive(Clone)]
pub(super) struct FlightModel {
    pub(super) model: Vec<u8>,
    motors: CompiledMotors,
    recovery: Vec<Id>,
    listed: FlightWarningList,
    /// Each set's structure, which a failed structure check prints.
    pub(super) structures: Vec<Option<MassBody>>,
}

/// The parts a flight's events name: the rocket, each motor's mount, each stage, each recovery device.
pub(super) type EventSources = (String, Vec<EventSource>, Vec<EventSource>, Vec<EventSource>);

impl FlightModel {
    /// The parts this model's flight names in its events, from the tree it was compiled on and its stages.
    pub(super) fn sources(&self, t: &Tree, stages: &[Id]) -> EventSources {
        (
            t.nodes[t.rocket].b.name.clone(),
            self.motors
                .compiled
                .iter()
                .map(|c| source(t, c.mount))
                .collect(),
            stages.iter().map(|&s| source(t, s)).collect(),
            self.recovery.iter().map(|&c| source(t, c)).collect(),
        )
    }
}

/// Everything a flight model is compiled from: the design as it stands (its tree whole, the state reads have computed
/// in it included, its term replacements, its nozzle setting and the length unit its warnings print in) and what the
/// flight's options hand the compile step. Any difference compiles the model again.
#[derive(PartialEq)]
struct FlightModelKey {
    /// The tree as `{:?}` writes it: every number exactly (the shortest text that reads back to the same bits, -0
    /// included) and NaN equal to NaN, where comparing the parts would find a NaN field unequal to itself.
    tree: String,
    models: Vec<&'static str>,
    aero_model: String,
    length_unit: String,
    drag_table: bool,
    stability_table: bool,
    rail_launcher: bool,
    control_fin: Option<String>,
}

/// The last flight model compiled: what it was compiled from, the tree as compiling it left it, the model, and how many
/// flights have reused it.
pub(super) struct CachedFlightModel {
    key: FlightModelKey,
    after: Tree,
    model: FlightModel,
    hits: u32,
}

fn source(t: &Tree, c: Id) -> EventSource {
    EventSource {
        name: t.nodes[c].b.name.clone(),
        id: t.nodes[c].app_id.clone(),
    }
}

impl Design {
    /// RASAero II's atmosphere and rail guide are for comparing the rasaeroA aero model with RASAero II, and fly on
    /// nothing else.
    pub(super) fn check_rasaero_air(&self, setup: &FlightSetup) -> Result<(), String> {
        if setup.rasaero_air && self.aero_model != "rasaeroA" {
            return Err(format!(
                "The RASAero II atmosphere flies only with the rasaeroA aero model, not {}",
                self.aero_model
            ));
        }
        self.check_rail_guide(setup.rasaero_rail_guide)
    }

    pub(super) fn apply_aero(&mut self, options: &Value) -> Result<(), String> {
        if let Some(model) = opt(options, "aeroModel") {
            let model = model
                .as_str()
                .ok_or("aeroModel must be a string")?
                .to_string();
            self.set_aero_model(&model)?;
        }
        Ok(())
    }

    /// What the event rules name, as the kernel numbers it: a stage by its place among the rocket's stages, a recovery
    /// device by its place among the launch configuration's active devices (the flight model's recovery ids).
    pub(super) fn rule_targets(&mut self) -> RuleTargets {
        let t = &mut self.tree;
        let stages: Vec<Option<String>> = t
            .get_stages()
            .into_iter()
            .map(|s| t.nodes[s].app_id.clone())
            .collect();
        let devices: Vec<Option<String>> = t
            .get_active_components(SELECTED)
            .into_iter()
            .filter(|&c| t.is_recovery_device(c))
            .map(|c| t.nodes[c].app_id.clone())
            .collect();
        // The core stage the rocket lifts off on: its motors light at launch, before a rule could ever act.
        let launch = t
            .get_active_stages(SELECTED)
            .into_iter()
            .rfind(|&s| !t.is_parallel(s))
            .and_then(|s| t.nodes[s].app_id.clone());
        RuleTargets {
            stages,
            devices,
            launch_stage: launch,
        }
    }

    /// RollControl.startSimulation: the first fin set (not a tube fin set) of the launch configuration's active parts,
    /// in the order getActiveComponents gives, whose name is exactly the one given; none at all fails the flight.
    fn control_fin_set(&mut self, name: &str) -> Result<Id, String> {
        let t = &mut self.tree;
        t.get_active_components(SELECTED)
            .into_iter()
            .find(|&c| t.is_fin_set(c) && t.nodes[c].b.name == name)
            .ok_or_else(|| format!("A fin set with name '{name}' was not found"))
    }

    /// The flight's model buffer over the stage sets, compiled for the lookup tables in use and RollControl's fin set.
    pub(super) fn compile_flight_model(
        &mut self,
        setup: &FlightSetup,
        control_fin_name: Option<&str>,
    ) -> Result<FlightModel, String> {
        let control_fin = match control_fin_name {
            Some(name) => Some(self.control_fin_set(name)?),
            None => None,
        };
        let models = self.models_for(setup.rasaero_rail_guide);
        let unit = self.length_unit.clone();
        let mut listed = FlightWarningList::default();
        let recovery_ids: Vec<Id> = {
            let t = &mut self.tree;
            t.get_active_components(SELECTED)
                .into_iter()
                .filter(|&c| t.is_recovery_device(c))
                .collect()
        };
        // OpenRocket flies a copy of the rocket, and computes the copy's bounds before it weighs anything, which
        // settles every active mass object's automatic radius and the packed length that follows it.
        let mut t = self.tree.clone();
        let sets = stage_sets(&mut t);
        t.invalidate_bounds(SELECTED);
        t.config_length(SELECTED);
        let mut compiled = Vec::new();
        for (i, active) in sets.iter().enumerate() {
            let cfg = if i == 0 {
                SELECTED
            } else {
                let cfg = t.new_config();
                for (n, &a) in active.iter().enumerate() {
                    t.set_stage_flag(cfg, n as i32, a);
                }
                cfg
            };
            let ref_length = reference_length(&mut t, cfg);
            let mut setup_i = FlightModelSetup {
                cfg,
                warnings: &mut listed,
                unit: &unit,
                recovery_ids: &recovery_ids,
                stage_set_count: if i == 0 { (sets.len() - 1) as u32 } else { 0 },
                drag_table: setup.drag_table,
                stability_table: setup.stability_table,
                rail_launcher: setup.rail_launcher,
                control_fin,
            };
            compiled.push(compile_aero_with(
                &mut t,
                ref_length,
                &models,
                0.0,
                true,
                Some(&mut setup_i),
            )?);
        }
        let model: Vec<u8> = compiled
            .iter()
            .flat_map(|c| c.model.iter().copied())
            .collect();
        let structures = compiled
            .iter()
            .map(|c| c.motors.as_ref().map(|m| m.structure))
            .collect();
        let launch = compiled.swap_remove(0);
        Ok(FlightModel {
            model,
            motors: launch.motors.ok_or("compiled motors")?,
            recovery: launch.recovery,
            listed,
            structures,
        })
    }

    /// The flight model for these options, compiled once per design: the one compiled last when nothing it was
    /// compiled from has changed since, else compiled again. A model reused leaves the tree as compiling it would, so
    /// a read after it answers as it would after a compile. A read between two flights that fills state the tree
    /// computes on demand (a part's cached location, which staticInfo fills) makes the next flight compile once more;
    /// once that state is filled, flights reuse the model until the design or the options the compile reads change.
    fn flight_model(
        &mut self,
        setup: &FlightSetup,
        control_fin_name: Option<&str>,
    ) -> Result<FlightModel, String> {
        let key = FlightModelKey {
            tree: format!("{:?}", self.tree),
            models: self.models_for(setup.rasaero_rail_guide),
            aero_model: self.aero_model.clone(),
            length_unit: self.length_unit.clone(),
            drag_table: setup.drag_table,
            stability_table: setup.stability_table,
            rail_launcher: setup.rail_launcher,
            control_fin: control_fin_name.map(str::to_string),
        };
        if let Some(cached) = &mut self.flight_model
            && cached.key == key
        {
            cached.hits += 1;
            self.tree = cached.after.clone();
            return Ok(cached.model.clone());
        }
        self.flight_model = None;
        let model = self.compile_flight_model(setup, control_fin_name)?;
        self.flight_model = Some(CachedFlightModel {
            key,
            after: self.tree.clone(),
            model: model.clone(),
            hits: 0,
        });
        Ok(model)
    }

    /// How many flights reused the flight model kept now, None when none is kept: a test's check on the cache.
    #[cfg(test)]
    pub fn flight_model_hits(&self) -> Option<u32> {
        self.flight_model.as_ref().map(|c| c.hits)
    }

    /// The flight's buffers: the model, the options and the rail exit probe's options when asked for.
    pub fn flight_buffers(&mut self, options: &Value) -> Result<FlightBuffers, String> {
        self.apply_aero(options)?;
        let targets = self.rule_targets();
        let setup = flight_setup(options, &targets)?;
        self.check_rasaero_air(&setup)?;
        let control = control_fin_name(options);
        let m = self.flight_model(&setup, control.as_deref())?;
        Ok(FlightBuffers {
            model: m.model,
            options: setup.options,
            probe: setup.probe,
        })
    }

    /// OpenRocketEngine.simulateJson's FlightResult, with where and why each branch stopped: the flight to the ground,
    /// every separated stage flown as a branch of its own, recovery, tumbling and warnings included, and the rail exit
    /// probe's rod length when asked for. Err is the message the facade's error envelope carries.
    pub fn flight(&mut self, options: &Value) -> Result<ShapedFlight, String> {
        self.flight_with(options, 0, 0)
    }

    /// `flight`, its flight (not the probe's) watched by the host's observer as `observe_flags` (OBSERVE_*) asks and
    /// extended by the host's extension at the hooks `extend_flags` (EXTEND_*) names; 0 for either does without. Watched
    /// alone, the answer is `flight`'s to the bit. Extended, it says `"extended": true`, and the rail exit probe's
    /// flight is not flown: its rod length, when asked for, is NaN.
    pub fn flight_with(
        &mut self,
        options: &Value,
        observe_flags: u32,
        extend_flags: u32,
    ) -> Result<ShapedFlight, String> {
        self.apply_aero(options)?;
        let targets = self.rule_targets();
        let setup = flight_setup(options, &targets)?;
        self.check_rasaero_air(&setup)?;
        let control = control_fin_name(options);
        let m = self.flight_model(&setup, control.as_deref())?;
        // simulateJson: the flight, then the rail exit probe's flight under the same conditions; either one failing
        // fails the whole read, with the message OpenRocket's exception carries.
        let fly = |options: &[u8]| {
            read_flight(&crate::flight(&m.model, options)).map_err(|stopped| match stopped {
                FlightStopped::Failed(failure, value) => {
                    failure_message(failure, value, &m.structures)
                }
                FlightStopped::Refused(status) => {
                    format!("astra kernel refused the flight (status {status})")
                }
            })
        };
        let stages = self.tree.get_stages();
        let t = &self.tree;
        let listed = |id: u32| -> Result<ListedWarning, String> {
            let w = m.listed.at(id as usize)?;
            Ok(ListedWarning {
                key: w.key.to_string(),
                text: w.text(t),
                priority: w.priority(),
                source_ids: w
                    .sources
                    .iter()
                    .flatten()
                    .filter_map(|&c| t.nodes[c].app_id.clone())
                    .collect(),
            })
        };
        let (rocket, mounts, stages, devices) = m.sources(t, &stages);
        let watcher = HostObserver::new(
            rocket.clone(),
            mounts.clone(),
            stages.clone(),
            devices.clone(),
            None,
        );
        let extension = HostExtension::new(
            rocket.clone(),
            mounts.clone(),
            stages.clone(),
            devices.clone(),
            None,
        );
        let who = FlightSources {
            rocket,
            mounts,
            stages,
            devices,
            listed: &listed,
        };
        let out = extend(extend_flags, Box::new(extension), || {
            observe(observe_flags, Box::new(watcher), || fly(&setup.options))
        })?;
        let rail_length = match &setup.probe {
            Some(_) if extend_flags != 0 => Some(f64::NAN),
            Some(p) => Some(fly(p)?.header.rail_length),
            None => None,
        };
        let mut shaped = shape_flight(
            &out,
            &who,
            setup.series,
            rail_length,
            setup.expressions.as_ref(),
        )?;
        if extend_flags != 0
            && let Value::Object(m) = &mut shaped.json
        {
            m.insert("extended".into(), Value::Bool(true));
        }
        Ok(shaped)
    }
}

/// The RollControl option's fin set name, when the flight runs it.
pub(super) fn control_fin_name(options: &Value) -> Option<String> {
    opt(options, "rollControl")
        .and_then(|r| r.get("controlFinName"))
        .and_then(Value::as_str)
        .map(str::to_string)
}
