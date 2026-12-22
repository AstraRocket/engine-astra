//! The design's batch: each sample set up as a host's batch sets it up for flight, over the base options in summary
//! mode with the batch's expressions, each distinct flight model compiled once, every sample flown by the kernel's
//! batch runner (sim::batch) and its row shaped as the contract's BatchSummary (front::sim::batch). The same plan laid
//! out as the runner's models and samples buffers is what the batch goldens record (tests/batches).
use super::Design;
use super::flight::{EventSources, control_fin_name};
use crate::bytes::write_at;
use crate::front::sim::batch::{batch_reductions, batch_summary, metric, reduction_code};
use crate::front::sim::extend::HostExtension;
use crate::front::sim::observe::HostObserver;
use crate::front::sim::setup::flight_setup;
use crate::layout::{BatchHeader, BatchModel, BatchSample, MassBody};
use crate::sim::extension::extend;
use crate::sim::flight::{Refused, StageSet};
use crate::sim::observer::observe;
use serde_json::{Map, Value};

/// What decides a sample's flight model: the aero models, the aero model's name (which also decides which published
/// nozzle exits fly), the length unit (warning texts), the lookup tables in use and RollControl's fin set.
#[derive(PartialEq)]
struct ModelKey {
    models: Vec<&'static str>,
    aero_model: String,
    unit: String,
    drag_table: bool,
    stability_table: bool,
    control_fin: Option<String>,
}

/// One compiled flight model: its stage sets as the kernel reads them (or the status it refuses them with), and each
/// set's structure, which a failed structure check prints.
struct Model {
    bytes: Vec<u8>,
    sets: Result<Vec<StageSet>, u32>,
    structures: Vec<Option<MassBody>>,
    /// The parts its events name: the rocket, each motor's mount, each stage, each recovery device.
    sources: EventSources,
}

/// One sample the kernel flies.
struct Flight {
    sample: usize,
    model: usize,
    options: Vec<u8>,
    probe: Option<Vec<u8>>,
}

/// A planned batch: each sample's answer so far (its error, or null for one that flies), the samples that fly, the
/// models they fly, the reductions' codes and each requested expression's place among the flown ones, the metrics
/// asked for and their bits.
struct Plan {
    out: Vec<Value>,
    flights: Vec<Flight>,
    models: Vec<Model>,
    codes: Vec<u32>,
    places: Option<Vec<Option<usize>>>,
    metrics: Vec<String>,
    bits: u32,
}

impl Design {
    /// The request planned: each sample's options set up, or its error in `out`, and each distinct flight model
    /// compiled once. A sample's aeroModel stays set on the design for the samples after it, as a flight's does. Err
    /// refuses the whole request: a metric or reduction the contract does not name.
    fn plan(&mut self, request: &Value) -> Result<Plan, String> {
        let strings = |v: &Value, what: &str| -> Result<Vec<String>, String> {
            match v {
                Value::Null => Ok(Vec::new()),
                Value::Array(a) => a
                    .iter()
                    .map(|s| {
                        s.as_str()
                            .map(str::to_string)
                            .ok_or_else(|| format!("{what} must be strings"))
                    })
                    .collect(),
                _ => Err(format!("{what} must be a list")),
            }
        };
        let metrics = strings(&request["metrics"], "metrics")?;
        let mut bits = 0;
        for m in &metrics {
            bits |= metric(m)
                .ok_or_else(|| format!("Unknown batch metric '{m}'"))?
                .0;
        }
        let list: &[Value] = request["expressions"].as_array().map_or(&[], Vec::as_slice);
        let mut reductions = Vec::with_capacity(list.len());
        let mut symbols = Vec::with_capacity(list.len());
        for e in list {
            let r = e["reduction"].as_str().unwrap_or_default();
            reductions.push(
                reduction_code(r).ok_or_else(|| format!("Unknown expression reduction '{r}'"))?,
            );
            symbols.push(e["symbol"].as_str().unwrap_or_default());
        }
        // The batch's expressions fly in every sample, and no others, as a host's batch flies them.
        let flown_list = (!list.is_empty()).then(|| {
            Value::Array(
                list.iter()
                    .map(|e| {
                        let mut e = e.as_object().cloned().unwrap_or_default();
                        e.remove("reduction");
                        Value::Object(e)
                    })
                    .collect(),
            )
        });
        let base = request["base"].as_object().cloned().unwrap_or_default();
        let samples: &[Value] = request["samples"].as_array().map_or(&[], Vec::as_slice);

        let mut out: Vec<Value> = Vec::with_capacity(samples.len());
        let mut flights: Vec<Flight> = Vec::new();
        let mut models: Vec<Model> = Vec::new();
        let mut model_of: Vec<(ModelKey, Result<usize, String>)> = Vec::new();
        let mut flown: Vec<String> = Vec::new();
        for (i, sample) in samples.iter().enumerate() {
            let mut options: Map<String, Value> = base.clone();
            if let Some(s) = sample.as_object() {
                options.extend(s.iter().map(|(k, v)| (k.clone(), v.clone())));
            }
            options.insert("series".into(), Value::String("summary".into()));
            match &flown_list {
                Some(l) => options.insert("expressions".into(), l.clone()),
                None => options.remove("expressions"),
            };
            let options = Value::Object(options);
            let planned = (|| -> Result<Flight, String> {
                self.apply_aero(&options)?;
                let targets = self.rule_targets();
                let setup = flight_setup(&options, &targets)?;
                self.check_rasaero_air(&setup)?;
                let control = control_fin_name(&options);
                let key = ModelKey {
                    models: self.models_for(setup.rasaero_rail_guide),
                    aero_model: self.aero_model.clone(),
                    unit: self.length_unit.clone(),
                    drag_table: setup.drag_table,
                    stability_table: setup.stability_table,
                    control_fin: control.clone(),
                };
                let at = match model_of.iter().position(|(k, _)| *k == key) {
                    Some(at) => at,
                    None => {
                        let compiled =
                            self.compile_flight_model(&setup, control.as_deref())
                                .map(|m| {
                                    let stages = self.tree.get_stages();
                                    let sources = m.sources(&self.tree, &stages);
                                    models.push(Model {
                                        sets: crate::read_stage_sets(&m.model),
                                        bytes: m.model,
                                        structures: m.structures,
                                        sources,
                                    });
                                    models.len() - 1
                                });
                        model_of.push((key, compiled));
                        model_of.len() - 1
                    }
                };
                let model = model_of[at].1.clone()?;
                flown = setup
                    .expressions
                    .as_ref()
                    .map(|e| e.symbols.clone())
                    .unwrap_or_default();
                Ok(Flight {
                    sample: i,
                    model,
                    options: setup.options,
                    probe: setup.probe,
                })
            })();
            match planned {
                Ok(f) => {
                    flights.push(f);
                    out.push(Value::Null);
                }
                Err(e) => {
                    let mut m = Map::new();
                    m.insert("error".into(), Value::String(e));
                    out.push(Value::Object(m));
                }
            }
        }

        let (codes, places) = if list.is_empty() {
            (Vec::new(), None)
        } else {
            let (codes, places) = batch_reductions(&symbols, &reductions, &flown);
            (codes, Some(places))
        };
        Ok(Plan {
            out,
            flights,
            models,
            codes,
            places,
            metrics,
            bits,
        })
    }

    /// BatchSummary per sample, in order: each sample flown over `base` with its own options, as one flight in summary
    /// mode, answering the figures `metrics` asks for and the batch's expressions reduced, or its own error. Err
    /// refuses the whole request: a metric or reduction the contract does not name.
    pub fn batch(&mut self, request: &Value) -> Result<Vec<Value>, String> {
        self.batch_with(request, 0, 0)
    }

    /// `batch`, each sample's flight (not its probe's) watched by the host's observer as `observe_flags` (OBSERVE_*)
    /// asks and extended by the host's extension at the hooks `extend_flags` (EXTEND_*) names; 0 for either does
    /// without. Watched alone, the answer is `batch`'s to the bit. Extended, each sample that flies says
    /// `"extended": true`, and no probe flight is flown.
    pub fn batch_with(
        &mut self,
        request: &Value,
        observe_flags: u32,
        extend_flags: u32,
    ) -> Result<Vec<Value>, String> {
        let Plan {
            mut out,
            flights,
            models,
            codes,
            places,
            metrics,
            bits,
        } = self.plan(request)?;
        let metric_names: Vec<&str> = metrics.iter().map(String::as_str).collect();
        for f in &flights {
            let m = &models[f.model];
            let (row, figures) = match &m.sets {
                Ok(sets) => {
                    let (rocket, mounts, stages, devices) = m.sources.clone();
                    let extension = HostExtension::new(
                        rocket.clone(),
                        mounts.clone(),
                        stages.clone(),
                        devices.clone(),
                        Some(f.sample),
                    );
                    let watcher =
                        HostObserver::new(rocket, mounts, stages, devices, Some(f.sample));
                    let probe = f.probe.as_deref().filter(|_| extend_flags == 0);
                    extend(extend_flags, Box::new(extension), || {
                        observe(observe_flags, Box::new(watcher), || {
                            crate::sim::batch::sample(sets, &f.options, probe, bits, &codes)
                        })
                    })
                }
                Err(status) => (
                    crate::sim::batch::refused(&Refused::status(*status)),
                    vec![f64::NAN; codes.len()],
                ),
            };
            out[f.sample] = batch_summary(
                &row,
                &metric_names,
                &figures,
                places.as_deref(),
                &m.structures,
            );
            if extend_flags != 0
                && m.sets.is_ok()
                && let Value::Object(o) = &mut out[f.sample]
            {
                o.insert("extended".into(), Value::Bool(true));
            }
        }
        Ok(out)
    }

    /// The runner's models buffer and samples buffer for the samples the request flies, as the batch goldens record
    /// them: every distinct model, then each sample's options and probe options, each 8-byte aligned, and the
    /// reductions after the sample rows.
    pub fn batch_buffers(&mut self, request: &Value) -> Result<(Vec<u8>, Vec<u8>), String> {
        let plan = self.plan(request)?;
        let align8 = |n: usize| n.next_multiple_of(8);
        let mut model_at = Vec::with_capacity(plan.models.len());
        let mut models_size = 0;
        for m in &plan.models {
            model_at.push(models_size);
            models_size = align8(models_size + m.bytes.len());
        }
        let mut models = vec![0u8; models_size];
        for (m, &at) in plan.models.iter().zip(&model_at) {
            models[at..at + m.bytes.len()].copy_from_slice(&m.bytes);
        }

        let reductions_at = size_of::<BatchHeader>()
            + plan.models.len() * size_of::<BatchModel>()
            + plan.flights.len() * size_of::<BatchSample>();
        let mut size = align8(reductions_at + plan.codes.len() * 4);
        let placed: Vec<(usize, usize)> = plan
            .flights
            .iter()
            .map(|f| {
                let options = size;
                size = align8(size + f.options.len());
                let probe = f.probe.as_ref().map_or(0, |p| {
                    let at = size;
                    size = align8(size + p.len());
                    at
                });
                (options, probe)
            })
            .collect();
        let mut samples = vec![0u8; size];
        write_at(
            &mut samples,
            0,
            BatchHeader {
                sample_count: plan.flights.len() as u32,
                model_count: plan.models.len() as u32,
                metrics: plan.bits,
                expression_count: plan.codes.len() as u32,
            },
        );
        for (k, &code) in plan.codes.iter().enumerate() {
            write_at(&mut samples, reductions_at + k * 4, code);
        }
        let mut at = size_of::<BatchHeader>();
        for (m, &offset) in plan.models.iter().zip(&model_at) {
            write_at(
                &mut samples,
                at,
                BatchModel {
                    offset: offset as u32,
                    length: m.bytes.len() as u32,
                },
            );
            at += size_of::<BatchModel>();
        }
        for (f, &(options, probe)) in plan.flights.iter().zip(&placed) {
            write_at(
                &mut samples,
                at,
                BatchSample {
                    model: f.model as u32,
                    options_offset: options as u32,
                    options_length: f.options.len() as u32,
                    probe_offset: probe as u32,
                    probe_length: f.probe.as_ref().map_or(0, Vec::len) as u32,
                    reserved: 0,
                },
            );
            at += size_of::<BatchSample>();
            samples[options..options + f.options.len()].copy_from_slice(&f.options);
            if let Some(p) = &f.probe {
                samples[probe..probe + p.len()].copy_from_slice(p);
            }
        }
        Ok((models, samples))
    }
}
