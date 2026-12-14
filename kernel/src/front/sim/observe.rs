//! The host's observer of a flight (sim/observer.rs): what the kernel tells the host as a flight flies, through two
//! host imports beside the clock (module `astra`).
//!
//! - `astra_observe_event(json, json_len, values, values_len)`: a message as JSON, with a point's values when it has
//!   one. `{"message": "begin", "sample", "again"}` when a flight begins (`again` for a batch sample flown again in
//!   full, which repeats its events); `{"message": "branch", "sample", "branch", "branchName"}` when a branch begins;
//!   `{"message": "event", "sample", "branch", "type", "time", "source"?, "sourceId"?}` for an event, written as the
//!   flight's answer writes it, with the branch's last point as it stands then.
//! - `astra_observe_step(sample, branch, values, values_len)`: a point stored and final.
//!
//! A point's values are its series in `series_keys` order (the `seriesKeys` helper), NaN for one not finite. `sample`
//! is the batch sample's index, -1 (null in JSON) for a flight. A native build keeps the messages for its tests.
use super::result::{EventSource, FlightSources, ListedWarning, branch_name, event, series_values};
use crate::layout::{FlightEventRow, FlightRow};
use crate::sim::observer::FlightObserver;
use serde_json::{Value, json};

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "astra")]
unsafe extern "C" {
    fn astra_observe_event(json: *const u8, json_len: usize, values: *const f64, values_len: usize);
    fn astra_observe_step(sample: i32, branch: u32, values: *const f64, values_len: usize);
}

/// A message the native build kept: its JSON (None for a step), the sample and branch of a step, and the values.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Debug)]
pub struct Observed {
    pub json: Option<Value>,
    pub step: Option<(i32, u32)>,
    pub values: Vec<f64>,
}

#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    static KEPT: std::cell::RefCell<Vec<Observed>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// The messages the native build kept since the last take.
#[cfg(not(target_arch = "wasm32"))]
pub fn take_observed() -> Vec<Observed> {
    KEPT.with_borrow_mut(core::mem::take)
}

fn send_message(json: &Value, values: &[f64]) {
    #[cfg(target_arch = "wasm32")]
    {
        let text = serde_json::to_vec(json).unwrap_or_default();
        // SAFETY: both buffers are live for the call, which only reads them.
        unsafe { astra_observe_event(text.as_ptr(), text.len(), values.as_ptr(), values.len()) }
    }
    #[cfg(not(target_arch = "wasm32"))]
    KEPT.with_borrow_mut(|k| {
        k.push(Observed {
            json: Some(json.clone()),
            step: None,
            values: values.to_vec(),
        })
    });
}

fn send_step(sample: i32, branch: u32, values: &[f64]) {
    #[cfg(target_arch = "wasm32")]
    // SAFETY: the buffer is live for the call, which only reads it.
    unsafe {
        astra_observe_step(sample, branch, values.as_ptr(), values.len())
    }
    #[cfg(not(target_arch = "wasm32"))]
    KEPT.with_borrow_mut(|k| {
        k.push(Observed {
            json: None,
            step: Some((sample, branch)),
            values: values.to_vec(),
        })
    });
}

/// An event's source names come from these; the front end's warning list is never read for an event.
fn no_listed(_: u32) -> Result<ListedWarning, String> {
    Err(String::new())
}

/// Tells the host each flight of one flight read or one batch sample.
pub struct HostObserver {
    sources: FlightSources<'static>,
    sample: Option<usize>,
    begun: bool,
    values: Vec<f64>,
}

impl HostObserver {
    /// For a flight of the design whose parts these are, or one batch sample's.
    pub fn new(
        rocket: String,
        mounts: Vec<EventSource>,
        stages: Vec<EventSource>,
        devices: Vec<EventSource>,
        sample: Option<usize>,
    ) -> HostObserver {
        HostObserver {
            sources: FlightSources {
                rocket,
                mounts,
                stages,
                devices,
                listed: &no_listed,
            },
            sample,
            begun: false,
            values: Vec::new(),
        }
    }

    fn sample_json(&self) -> Value {
        self.sample.map_or(Value::Null, |s| json!(s))
    }

    fn sample_index(&self) -> i32 {
        self.sample.map_or(-1, |s| s as i32)
    }
}

impl FlightObserver for HostObserver {
    fn begin(&mut self) {
        let again = self.begun;
        self.begun = true;
        send_message(
            &json!({ "message": "begin", "sample": self.sample_json(), "again": again }),
            &[],
        );
    }

    fn branch(&mut self, branch: u32, stage: u32) {
        send_message(
            &json!({
                "message": "branch",
                "sample": self.sample_json(),
                "branch": branch,
                "branchName": branch_name(stage, &self.sources),
            }),
            &[],
        );
    }

    fn event(&mut self, branch: u32, e: &FlightEventRow, row: Option<&FlightRow>) {
        let mut m = serde_json::Map::new();
        m.insert("message".into(), json!("event"));
        m.insert("sample".into(), self.sample_json());
        m.insert("branch".into(), json!(branch));
        if let Value::Object(fields) = event(e, &self.sources) {
            m.extend(fields);
        }
        match row {
            Some(r) => series_values(r, &mut self.values),
            None => self.values.clear(),
        }
        send_message(&Value::Object(m), &self.values);
    }

    fn step(&mut self, branch: u32, row: &FlightRow) {
        series_values(row, &mut self.values);
        send_step(self.sample_index(), branch, &self.values);
    }
}
