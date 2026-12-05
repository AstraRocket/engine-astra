//! Malformed buffers: every recorded flight's model and options buffers and every recorded batch's buffers, cut short
//! at many lengths and with each header count field set to 0, 1, a large count and u32::MAX, handed to every entry
//! point. Each must answer with a status (a refusal, or a flight of whatever the bytes now say) and never panic: in
//! WASM a panic is a trap, which takes the whole kernel instance down with it.
//!
//! Every case runs, and the test lists each one that panicked.
use astra_kernel::layout::{
    AeroInstance, AeroPart, BatchHeader, BatchModel, BatchResultRow, BatchSample, BodyAero,
    ButtonAero, DampingFin, ExpressionSet, FinAero, FlightLevel, FlightOptions, FlightRow,
    FlightTableRow, LugAero, MassBody, ModelEntry, ModelHeader, ModelWarning, MotorEntry,
    MotorPlacement, RecoveryEntry, ReplayPoint, STATUS_OK, StageEntry, SweepPoint, SweepRequest,
    TableGrid, TableRow, TubeFinAero,
};
use core::mem::offset_of;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};

/// The values each count field is set to in turn.
const COUNTS: [u32; 4] = [0, 1, 1 << 20, u32::MAX];

/// Lengths each buffer is cut to: every 8 bytes through its first header and a little past, then 40 more spread
/// over the rest.
fn cuts(len: usize, head: usize) -> Vec<usize> {
    let mut out: Vec<usize> = (0..len.min(head + 64)).step_by(8).collect();
    out.extend((1..=40).map(|i| len * i / 41));
    out.push(len.saturating_sub(1));
    out.sort_unstable();
    out.dedup();
    out.retain(|&n| n < len);
    out
}

fn read<T: Copy>(bytes: &[u8], at: usize) -> T {
    assert!(bytes.len() >= at + size_of::<T>(), "short buffer");
    // SAFETY: the bounds were checked above; read_unaligned needs no alignment.
    unsafe { core::ptr::read_unaligned(bytes.as_ptr().add(at).cast::<T>()) }
}

fn bytes_of<T: Copy>(value: &T) -> Vec<u8> {
    // SAFETY: T is a repr(C) layout struct of plain numbers.
    unsafe { core::slice::from_raw_parts((value as *const T).cast::<u8>(), size_of::<T>()) }
        .to_vec()
}

/// `bytes` with the u32 at `at` set to `value`.
fn with_u32(bytes: &[u8], at: usize, value: u32) -> Vec<u8> {
    let mut out = bytes.to_vec();
    out[at..at + 4].copy_from_slice(&value.to_le_bytes());
    out
}

/// Every u32 count field of a ModelHeader: its tables' counts and the counts it indexes by.
const MODEL_COUNTS: [usize; 22] = [
    offset_of!(ModelHeader, component_count),
    offset_of!(ModelHeader, stage_count),
    offset_of!(ModelHeader, instance_count),
    offset_of!(ModelHeader, body_count),
    offset_of!(ModelHeader, fin_count),
    offset_of!(ModelHeader, tube_fin_count),
    offset_of!(ModelHeader, model_count),
    offset_of!(ModelHeader, part_count),
    offset_of!(ModelHeader, lug_count),
    offset_of!(ModelHeader, button_count),
    offset_of!(ModelHeader, pool_count),
    offset_of!(ModelHeader, stage_entry_count),
    offset_of!(ModelHeader, motor_count),
    offset_of!(ModelHeader, placement_count),
    offset_of!(ModelHeader, mass_body_count),
    offset_of!(ModelHeader, recovery_count),
    offset_of!(ModelHeader, damping_fin_count),
    offset_of!(ModelHeader, stage_set_count),
    offset_of!(ModelHeader, warning_count),
    offset_of!(ModelHeader, top_stage),
    offset_of!(ModelHeader, flags),
    offset_of!(ModelHeader, perfect_finish),
];

/// Where each stage set's model starts in a flight's model buffer: the launch configuration's at 0, then the
/// `stage_set_count` its header names, each right after the one before.
fn model_starts(bytes: &[u8]) -> Vec<usize> {
    let first: ModelHeader = read(bytes, 0);
    let mut starts = vec![0];
    let mut at = 0;
    for _ in 0..=first.stage_set_count {
        let h: ModelHeader = read(bytes, at);
        let tables = [
            (h.model_count, size_of::<ModelEntry>()),
            (h.part_count, size_of::<AeroPart>()),
            (h.instance_count, size_of::<AeroInstance>()),
            (h.body_count, size_of::<BodyAero>()),
            (h.fin_count, size_of::<FinAero>()),
            (h.tube_fin_count, size_of::<TubeFinAero>()),
            (h.lug_count, size_of::<LugAero>()),
            (h.button_count, size_of::<ButtonAero>()),
            (h.pool_count, size_of::<f64>()),
            (h.stage_entry_count, size_of::<StageEntry>()),
            (h.motor_count, size_of::<MotorEntry>()),
            (h.placement_count, size_of::<MotorPlacement>()),
            (h.mass_body_count, size_of::<MassBody>()),
            (h.recovery_count, size_of::<RecoveryEntry>()),
            (h.damping_fin_count, size_of::<DampingFin>()),
            (h.warning_count, size_of::<ModelWarning>()),
        ];
        at += size_of::<ModelHeader>()
            + tables
                .iter()
                .map(|&(n, size)| n as usize * size)
                .sum::<usize>();
        starts.push(at);
    }
    assert_eq!(at, bytes.len(), "the stage sets end where the buffer does");
    starts.pop();
    starts
}

/// Every u32 count field of an options buffer: FlightOptions', then its ExpressionSet's, when it has one.
fn option_counts(options: &[u8]) -> Vec<usize> {
    let mut out = vec![
        offset_of!(FlightOptions, atmosphere_level_count),
        offset_of!(FlightOptions, wind_level_count),
        offset_of!(FlightOptions, drag_row_count),
        offset_of!(FlightOptions, stability_row_count),
        offset_of!(FlightOptions, expressions),
        offset_of!(FlightOptions, atmosphere),
    ];
    let o: FlightOptions = read(options, 0);
    if o.expressions != 0 {
        let set = size_of::<FlightOptions>()
            + (o.atmosphere_level_count + o.wind_level_count) as usize * size_of::<FlightLevel>()
            + (o.drag_row_count + o.stability_row_count) as usize * size_of::<FlightTableRow>();
        out.extend([
            set + offset_of!(ExpressionSet, expression_count),
            set + offset_of!(ExpressionSet, part_count),
            set + offset_of!(ExpressionSet, op_count),
            set + offset_of!(ExpressionSet, constant_count),
        ]);
    }
    out
}

/// A sweep request of a few points at an angle.
fn sweep_request(points: u32) -> Vec<u8> {
    let mut out = bytes_of(&SweepRequest {
        point_count: points,
        reserved: 0,
        aoa: 0.05,
        theta: 0.0,
        roll_rate: 0.0,
    });
    for i in 0..points.min(3) {
        out.extend(bytes_of(&SweepPoint {
            mach: 0.3 + 0.4 * f64::from(i),
            altitude: 1000.0,
            has_altitude: i % 2,
            reserved: 0,
        }));
    }
    out
}

/// A table grid of these Mach numbers and angles, its counts as given.
fn grid(machs: u32, aoas: u32) -> Vec<u8> {
    let mut out = bytes_of(&TableGrid {
        mach_count: machs,
        aoa_count: aoas,
    });
    for v in [0.1, 0.8, 1.5, 0.0, 0.1] {
        out.extend(f64::to_le_bytes(v));
    }
    out
}

/// Every entry point that reads a model buffer, on these bytes.
fn every_model_read(model: &[u8]) {
    let _ = astra_kernel::check_model(model);
    let _ = astra_kernel::aero_forces(model, 0.3, 0.05, 0.0);
    let _ = astra_kernel::worst_theta(model, 0.3, 0.05);
    let mut out = vec![0u8; 1 << 16];
    let _ = astra_kernel::aero_point(model, 0.5, 0.05, &mut out);
    let _ = astra_kernel::aero_sweep(model, &sweep_request(3), &mut out);
    let _ = astra_kernel::aero_table(model, &grid(3, 2), &mut out);
    let _ = astra_kernel::motor_timeline(model, &mut out);
    let _ = astra_kernel::motor_eval(model, 1.0, 101_325.0, &mut out);
}

/// A few recorded points to replay expressions over.
fn replay_rows(count: usize) -> Vec<u8> {
    let mut out = Vec::new();
    for i in 0..count {
        let mut row = vec![0u8; size_of::<FlightRow>()];
        let time = offset_of!(FlightRow, time);
        row[time..time + 8].copy_from_slice(&(i as f64 * 0.01).to_le_bytes());
        let altitude = offset_of!(FlightRow, altitude);
        row[altitude..altitude + 8].copy_from_slice(&(i as f64).to_le_bytes());
        out.extend(row);
    }
    for _ in 0..count {
        out.extend(bytes_of(&ReplayPoint {
            stored: u32::MAX,
            posted: 1,
            time_step: 0.01,
        }));
    }
    out
}

/// Runs every case, collecting each one that panicked.
struct Cases {
    panicked: Vec<String>,
    run: usize,
}

impl Cases {
    fn new() -> Self {
        Self {
            panicked: Vec::new(),
            run: 0,
        }
    }

    fn case(&mut self, name: impl FnOnce() -> String, f: impl FnOnce()) {
        self.run += 1;
        if catch_unwind(AssertUnwindSafe(f)).is_err() {
            self.panicked.push(name());
        }
    }

    fn finish(self) {
        assert!(self.run > 0, "no cases ran");
        assert!(
            self.panicked.is_empty(),
            "{} of {} malformed cases panicked:\n{}",
            self.panicked.len(),
            self.run,
            self.panicked.join("\n")
        );
    }
}

fn recorded(dir: &Path, suffix: &str) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .expect("recorded buffers")
        .filter_map(|e| {
            let f = e.ok()?.file_name().into_string().ok()?;
            f.strip_suffix(suffix).map(str::to_string)
        })
        .collect();
    names.sort();
    assert!(!names.is_empty(), "nothing recorded in {}", dir.display());
    names
}

fn tests_dir(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join(name)
}

#[test]
fn malformed_models_never_panic() {
    let dir = tests_dir("flights");
    let mut cases = Cases::new();
    for name in recorded(&dir, ".model.bin") {
        let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
        let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
        for len in cuts(model.len(), size_of::<ModelHeader>()) {
            cases.case(
                || format!("{name}: model cut to {len} bytes"),
                || {
                    every_model_read(&model[..len]);
                    let _ = astra_kernel::flight(&model[..len], &options);
                },
            );
        }
        for start in model_starts(&model) {
            for field in MODEL_COUNTS {
                for value in COUNTS {
                    let bad = with_u32(&model, start + field, value);
                    cases.case(
                        || format!("{name}: model at {start}, field at {field} set to {value}"),
                        || {
                            every_model_read(&bad[start..]);
                            let _ = astra_kernel::flight(&bad, &options);
                        },
                    );
                }
            }
        }
    }
    cases.finish();
}

#[test]
fn malformed_options_never_panic() {
    let dir = tests_dir("flights");
    let mut cases = Cases::new();
    for name in recorded(&dir, ".model.bin") {
        let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
        let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
        let rows = replay_rows(4);
        for len in cuts(options.len(), size_of::<FlightOptions>()) {
            cases.case(
                || format!("{name}: options cut to {len} bytes"),
                || {
                    let _ = astra_kernel::flight(&model, &options[..len]);
                    let _ = astra_kernel::expression_replay(&options[..len], &rows, 4);
                },
            );
        }
        for field in option_counts(&options) {
            for value in COUNTS {
                let bad = with_u32(&options, field, value);
                cases.case(
                    || format!("{name}: options field at {field} set to {value}"),
                    || {
                        let _ = astra_kernel::flight(&model, &bad);
                        let _ = astra_kernel::expression_replay(&bad, &rows, 4);
                    },
                );
            }
        }
        // Replay rows shorter than their count says, and counts whose rows' size overflows.
        for count in [5, usize::MAX / size_of::<FlightRow>() + 1, usize::MAX] {
            cases.case(
                || format!("{name}: replay of {count} rows over 4"),
                || {
                    let _ = astra_kernel::expression_replay(&options, &rows, count);
                },
            );
        }
    }
    cases.finish();
}

#[test]
fn malformed_requests_never_panic() {
    let dir = tests_dir("flights");
    let model = std::fs::read(dir.join("a-simple-model-rocket.model.bin")).expect("model");
    let mut cases = Cases::new();
    let mut out = vec![0u8; 1 << 16];
    let request = sweep_request(3);
    for len in 0..request.len() {
        cases.case(
            || format!("sweep request cut to {len} bytes"),
            || {
                let _ = astra_kernel::aero_sweep(&model, &request[..len], &mut out);
            },
        );
    }
    for value in COUNTS {
        cases.case(
            || format!("sweep request of {value} points"),
            || {
                let _ = astra_kernel::aero_sweep(&model, &sweep_request(value), &mut out);
            },
        );
    }
    let rows = vec![0u8; 6 * size_of::<TableRow>()];
    for machs in COUNTS {
        for aoas in COUNTS {
            let g = grid(machs, aoas);
            cases.case(
                || format!("table grid of {machs} x {aoas}"),
                || {
                    let _ = astra_kernel::aero_table(&model, &g, &mut out);
                    let _ = astra_kernel::aero_table_lookup(&g, &rows, 0.5, 0.05, &mut out);
                },
            );
        }
    }
    let g = grid(3, 2);
    for len in 0..g.len() {
        cases.case(
            || format!("table grid cut to {len} bytes"),
            || {
                let _ = astra_kernel::aero_table(&model, &g[..len], &mut out);
                let _ = astra_kernel::aero_table_lookup(&g[..len], &rows, 0.5, 0.05, &mut out);
            },
        );
    }
    for len in (0..rows.len()).step_by(8) {
        cases.case(
            || format!("table rows cut to {len} bytes"),
            || {
                let _ = astra_kernel::aero_table_lookup(&g, &rows[..len], 0.5, 0.05, &mut out);
            },
        );
    }
    // Outputs shorter than their answers.
    for len in [0, 1, 8, 31] {
        cases.case(
            || format!("outputs of {len} bytes"),
            || {
                let mut short = vec![0u8; len];
                let _ = astra_kernel::aero_sweep(&model, &request, &mut short);
                let _ = astra_kernel::aero_table(&model, &g, &mut short);
                let _ = astra_kernel::aero_table_lookup(&g, &rows, 0.5, 0.05, &mut short);
                let _ = astra_kernel::aero_point(&model, 0.5, 0.05, &mut short);
                let _ = astra_kernel::motor_timeline(&model, &mut short);
                let _ = astra_kernel::motor_eval(&model, 1.0, 101_325.0, &mut short);
            },
        );
    }
    cases.finish();
}

/// Every u32 count, offset and length field of a samples buffer: BatchHeader's, then each BatchModel's and the first
/// BatchSample's.
fn sample_fields(samples: &[u8]) -> Vec<usize> {
    let h: BatchHeader = read(samples, 0);
    let mut out = vec![
        offset_of!(BatchHeader, sample_count),
        offset_of!(BatchHeader, model_count),
        offset_of!(BatchHeader, expression_count),
        offset_of!(BatchHeader, metrics),
    ];
    let models_at = size_of::<BatchHeader>();
    for m in 0..h.model_count as usize {
        let at = models_at + m * size_of::<BatchModel>();
        out.extend([
            at + offset_of!(BatchModel, offset),
            at + offset_of!(BatchModel, length),
        ]);
    }
    let first = models_at + h.model_count as usize * size_of::<BatchModel>();
    out.extend([
        first + offset_of!(BatchSample, model),
        first + offset_of!(BatchSample, options_offset),
        first + offset_of!(BatchSample, options_length),
        first + offset_of!(BatchSample, probe_offset),
        first + offset_of!(BatchSample, probe_length),
    ]);
    out
}

/// The samples buffer cut to its first two samples, which keeps the cases quick: their reductions move up behind
/// the two rows, and every options buffer stays where its row says.
fn first_two_samples(samples: &[u8]) -> Vec<u8> {
    let h: BatchHeader = read(samples, 0);
    let rows_at = size_of::<BatchHeader>() + h.model_count as usize * size_of::<BatchModel>();
    let reductions = h.expression_count as usize * size_of::<u32>();
    let from = rows_at + h.sample_count as usize * size_of::<BatchSample>();
    let kept = h.sample_count.min(2);
    let to = rows_at + kept as usize * size_of::<BatchSample>();
    let mut out = with_u32(samples, offset_of!(BatchHeader, sample_count), kept);
    out.copy_within(from..from + reductions, to);
    out
}

/// A batch on these buffers, its output sized for the samples buffer's own counts when they are sane.
fn fly_batch(models: &[u8], samples: &[u8]) {
    let size = (samples.len() >= size_of::<BatchHeader>())
        .then(|| read::<BatchHeader>(samples, 0))
        .and_then(|h| {
            astra_kernel::batch_size(h.sample_count as usize, h.expression_count as usize)
        })
        .filter(|&size| size <= 1 << 24)
        .unwrap_or(64);
    let mut out = vec![0u8; size];
    let _ = astra_kernel::batch(models, samples, &mut out);
}

#[test]
fn malformed_batches_never_panic() {
    let dir = tests_dir("batches");
    let mut cases = Cases::new();
    for name in recorded(&dir, ".samples.bin") {
        let models = std::fs::read(dir.join(format!("{name}.models.bin"))).expect("models");
        let samples = std::fs::read(dir.join(format!("{name}.samples.bin"))).expect("samples");
        let few = first_two_samples(&samples);
        let h: BatchHeader = read(&few, 0);
        let size = astra_kernel::batch_size(h.sample_count as usize, h.expression_count as usize);
        let mut out = vec![0u8; size.expect("a batch's size")];
        assert_eq!(
            astra_kernel::batch(&models, &few, &mut out),
            STATUS_OK,
            "{name}"
        );
        let first: BatchResultRow = read(&out, 0);
        assert_eq!(first.status, STATUS_OK, "{name}: the cut batch still flies");
        for len in cuts(few.len(), size_of::<BatchHeader>()) {
            cases.case(
                || format!("{name}: samples cut to {len} bytes"),
                || fly_batch(&models, &few[..len]),
            );
        }
        for len in cuts(models.len(), size_of::<ModelHeader>())
            .into_iter()
            .take(12)
        {
            cases.case(
                || format!("{name}: models cut to {len} bytes"),
                || fly_batch(&models[..len], &few),
            );
        }
        for field in sample_fields(&few) {
            for value in COUNTS {
                let bad = with_u32(&few, field, value);
                cases.case(
                    || format!("{name}: samples field at {field} set to {value}"),
                    || fly_batch(&models, &bad),
                );
            }
        }
    }
    cases.finish();
}
