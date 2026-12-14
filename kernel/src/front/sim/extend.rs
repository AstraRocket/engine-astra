//! The host's extension of a flight (sim/extension.rs): the kernel calls the host at each hook the call's `extend`
//! argument names, through two host imports beside the observer's (module `astra`), and reads back what the host wrote.
//!
//! - `astra_extend_message(json, json_len, values, values_len) -> i32`: a message as JSON.
//!   `{"message": "start", "sample", "again", "rocket", "stages", "mounts", "devices"}` when a flight begins (`again` for
//!   a batch sample flown again in full; `stages` by stage number, `devices` by device id, `mounts` by motor, each
//!   `{"name", "id"?}`); `{"message": "end", "sample", "failed"}` when it has ended; `{"message": "event", "sample",
//!   "branch", "type", "time", "source"?, "sourceId"?}` for an event about to be handled, written as the flight's answer
//!   writes it, with the step values. Start and end have no values.
//! - `astra_extend(hook, branch, values, values_len) -> i32`: any other hook (EXTEND_*), with its values.
//!
//! The values are sim/extension.rs's layouts; the step values (pre step, post step, event) are followed by the branch's
//! last stored point in `series_keys` order (NaN for none), which the host may read but not change. The host writes
//! its changes into the values in place and answers 0 to go on, 1 to skip an event, 2 to stop the flight.
//!
//! `sample` is the batch sample's index, null for a flight. A native build answers through `set_native_host`, for its
//! tests.
use super::result::{EventSource, FlightSources, ListedWarning, event, series_values};
use crate::layout::{FlightEventRow, FlightRow};
use crate::sim::extension::{FlightExtension, Reply, step};
use serde_json::{Value, json};

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "astra")]
unsafe extern "C" {
    fn astra_extend_message(
        json: *const u8,
        json_len: usize,
        values: *mut f64,
        values_len: usize,
    ) -> i32;
    fn astra_extend(hook: u32, branch: u32, values: *mut f64, values_len: usize) -> i32;
}

/// What a native build's tests answer the kernel with, as a wasm host's two imports do.
#[cfg(not(target_arch = "wasm32"))]
pub trait NativeHost {
    fn message(&mut self, json: &Value, values: &mut [f64]) -> i32;
    fn hook(&mut self, hook: u32, branch: u32, values: &mut [f64]) -> i32;
}

#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    static NATIVE: std::cell::RefCell<Option<Box<dyn NativeHost>>> = const { std::cell::RefCell::new(None) };
}

/// Installs (or with None removes) the native build's host on this thread; returns the one it replaces.
#[cfg(not(target_arch = "wasm32"))]
pub fn set_native_host(host: Option<Box<dyn NativeHost>>) -> Option<Box<dyn NativeHost>> {
    NATIVE.with_borrow_mut(|n| core::mem::replace(n, host))
}

fn send_message(json: &Value, values: &mut [f64]) -> i32 {
    #[cfg(target_arch = "wasm32")]
    {
        let text = serde_json::to_vec(json).unwrap_or_default();
        // SAFETY: both buffers are live for the call; the host only writes inside `values`.
        unsafe {
            astra_extend_message(text.as_ptr(), text.len(), values.as_mut_ptr(), values.len())
        }
    }
    #[cfg(not(target_arch = "wasm32"))]
    NATIVE.with_borrow_mut(|n| n.as_mut().map_or(0, |n| n.message(json, values)))
}

fn send_hook(hook: u32, branch: u32, values: &mut [f64]) -> i32 {
    #[cfg(target_arch = "wasm32")]
    // SAFETY: the buffer is live for the call; the host only writes inside it.
    unsafe {
        astra_extend(hook, branch, values.as_mut_ptr(), values.len())
    }
    #[cfg(not(target_arch = "wasm32"))]
    NATIVE.with_borrow_mut(|n| n.as_mut().map_or(0, |n| n.hook(hook, branch, values)))
}

/// An event's source names come from these; the front end's warning list is never read for an event.
fn no_listed(_: u32) -> Result<ListedWarning, String> {
    Err(String::new())
}

fn sources_json(list: &[EventSource]) -> Value {
    Value::Array(
        list.iter()
            .map(|s| match &s.id {
                Some(id) => json!({ "name": s.name, "id": id }),
                None => json!({ "name": s.name }),
            })
            .collect(),
    )
}

/// Calls the host at each hook of one flight read or one batch sample.
pub struct HostExtension {
    sources: FlightSources<'static>,
    sample: Option<usize>,
    begun: bool,
    /// The step values with the last point's series after them, sent as one buffer.
    values: Vec<f64>,
    series: Vec<f64>,
}

impl HostExtension {
    /// For a flight of the design whose parts these are, or one batch sample's.
    pub fn new(
        rocket: String,
        mounts: Vec<EventSource>,
        stages: Vec<EventSource>,
        devices: Vec<EventSource>,
        sample: Option<usize>,
    ) -> HostExtension {
        HostExtension {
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
            series: Vec::new(),
        }
    }

    fn sample_json(&self) -> Value {
        self.sample.map_or(Value::Null, |s| json!(s))
    }

    /// The step values with the row's series after them, sent, and the step values copied back.
    fn send_step(
        &mut self,
        values: &mut [f64],
        row: Option<&FlightRow>,
        send: impl FnOnce(&mut [f64]) -> i32,
    ) -> Reply {
        series_values(row.unwrap_or(&FlightRow::nan()), &mut self.series);
        self.values.clear();
        self.values.extend_from_slice(&values[..step::SERIES]);
        self.values.extend_from_slice(&self.series);
        let reply = Reply::from_code(send(&mut self.values));
        values[..step::SERIES].copy_from_slice(&self.values[..step::SERIES]);
        reply
    }
}

impl FlightExtension for HostExtension {
    fn start(&mut self) -> Reply {
        let again = self.begun;
        self.begun = true;
        let s = &self.sources;
        let message = json!({
            "message": "start",
            "sample": self.sample_json(),
            "again": again,
            "rocket": s.rocket,
            "stages": sources_json(&s.stages),
            "mounts": sources_json(&s.mounts),
            "devices": sources_json(&s.devices),
        });
        Reply::from_code(send_message(&message, &mut []))
    }

    fn end(&mut self, failed: bool) {
        let message = json!({ "message": "end", "sample": self.sample_json(), "failed": failed });
        send_message(&message, &mut []);
    }

    fn event(
        &mut self,
        branch: u32,
        e: &FlightEventRow,
        values: &mut [f64],
        row: Option<&FlightRow>,
    ) -> Reply {
        let mut m = serde_json::Map::new();
        m.insert("message".into(), json!("event"));
        m.insert("sample".into(), self.sample_json());
        m.insert("branch".into(), json!(branch));
        if let Value::Object(fields) = event(e, &self.sources) {
            m.extend(fields);
        }
        let message = Value::Object(m);
        self.send_step(values, row, |v| send_message(&message, v))
    }

    fn step(
        &mut self,
        hook: u32,
        branch: u32,
        values: &mut [f64],
        row: Option<&FlightRow>,
    ) -> Reply {
        self.send_step(values, row, |v| send_hook(hook, branch, v))
    }

    fn hook(&mut self, hook: u32, branch: u32, values: &mut [f64]) -> Reply {
        Reply::from_code(send_hook(hook, branch, values))
    }
}
