//! The batch runner's goldens.
//!
//! Every recorded flight in tests/flights flown as a one-sample batch gives its single flight's summary to the bit,
//! with no sample flown again in full: the streamed summary is the recorded one.
//!
//! Each recorded batch in tests/batches (a models buffer and a samples buffer the front end compiled, written by
//! web/tests/engine/astraBatch.kernel.test.ts) flown natively, its whole answer hashed and held to the line in
//! tests/batches/golden.txt. The web test flies the same buffers on the WASM build and must print the same lines.
//!
//! `ASTRA_WRITE_GOLDEN=1 cargo test --test batch_golden` rewrites golden.txt after a deliberate change.
use astra_kernel::layout::{
    BatchHeader, BatchModel, BatchResultRow, BatchSample, FlightBranchRow, FlightEventRow,
    FlightHeader, FlightRow, FlightWarningRow, REDUCE_APOGEE, REDUCE_BURNOUT, REDUCE_DEPLOYMENT,
    REDUCE_FINAL, REDUCE_MAX, REDUCE_MIN, REDUCE_SEPARATION, STATUS_BAD_BATCH, STATUS_BAD_INDEX,
    STATUS_OK, STATUS_SHORT_OUTPUT,
};
use astra_kernel::sim::expressions::reduce;
use std::path::PathBuf;

/// FNV-1a, 64 bits, over every byte of the answer but the failure weight of each of its `count` rows that flew: only a
/// failed sample sets it, and the lines hold every other byte.
fn fnv1a(bytes: &[u8], count: usize) -> u64 {
    let row = size_of::<BatchResultRow>();
    let at = core::mem::offset_of!(BatchResultRow, failure_w);
    let weight = at..at + size_of::<f64>();
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for (i, b) in bytes.iter().enumerate() {
        if i < count * row
            && weight.contains(&(i % row))
            && read::<BatchResultRow>(bytes, i / row * row).status == STATUS_OK
        {
            continue;
        }
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn bytes_of<T: Copy>(value: &T) -> &[u8] {
    // SAFETY: T is a repr(C) layout struct of plain numbers.
    unsafe { core::slice::from_raw_parts((value as *const T).cast::<u8>(), size_of::<T>()) }
}

fn read<T: Copy>(bytes: &[u8], at: usize) -> T {
    assert!(bytes.len() >= at + size_of::<T>(), "short buffer");
    // SAFETY: the bounds were checked above; read_unaligned needs no alignment.
    unsafe { core::ptr::read_unaligned(bytes.as_ptr().add(at).cast::<T>()) }
}

/// A samples buffer of one model and these options buffers, every figure asked for.
fn samples(options: &[&[u8]]) -> Vec<u8> {
    samples_reducing(options, &[])
}

/// A samples buffer of one model and these options buffers, every figure asked for, each of the options' expressions
/// reduced as `reductions` says.
fn samples_reducing(options: &[&[u8]], reductions: &[u32]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(bytes_of(&BatchHeader {
        sample_count: options.len() as u32,
        model_count: 1,
        metrics: 0x3ff,
        expression_count: reductions.len() as u32,
    }));
    out.extend_from_slice(bytes_of(&BatchModel {
        offset: 0,
        length: u32::MAX,
    }));
    let reductions_at = out.len() + options.len() * size_of::<BatchSample>();
    let mut at = (reductions_at + reductions.len() * 4).next_multiple_of(8);
    for o in options {
        out.extend_from_slice(bytes_of(&BatchSample {
            model: 0,
            options_offset: at as u32,
            options_length: o.len() as u32,
            probe_offset: 0,
            probe_length: 0,
            reserved: 0,
        }));
        at += o.len().next_multiple_of(8);
    }
    for r in reductions {
        out.extend_from_slice(&r.to_le_bytes());
    }
    out.resize(out.len().next_multiple_of(8), 0);
    for o in options {
        out.extend_from_slice(o);
        out.resize(out.len().next_multiple_of(8), 0);
    }
    out
}

/// A batch's answer: one row per sample, then each sample's expression figures.
fn fly(model: &[u8], samples: &mut [u8]) -> Vec<u8> {
    // The model row names the whole models buffer.
    let at = size_of::<BatchHeader>() + core::mem::offset_of!(BatchModel, length);
    samples[at..at + 4].copy_from_slice(&(model.len() as u32).to_le_bytes());
    let h = read::<BatchHeader>(samples, 0);
    let size = astra_kernel::batch_size(h.sample_count as usize, h.expression_count as usize);
    let mut out = vec![0u8; size.expect("a batch's size")];
    assert_eq!(astra_kernel::batch(model, samples, &mut out), STATUS_OK);
    out
}

/// A flight answer's first branch: its rows, its expression values (the header's count of them per row) and its
/// events.
fn first_branch(answer: &[u8]) -> (Vec<FlightRow>, Vec<f64>, usize, Vec<FlightEventRow>) {
    let h: FlightHeader = read(answer, 0);
    let n = h.expression_count as usize;
    let first: FlightBranchRow = read(answer, size_of::<FlightHeader>());
    let rows_at =
        size_of::<FlightHeader>() + h.branch_count as usize * size_of::<FlightBranchRow>();
    let rows = (0..first.row_count as usize)
        .map(|i| read(answer, rows_at + i * size_of::<FlightRow>()))
        .collect();
    let values_at = rows_at
        + h.row_count as usize * size_of::<FlightRow>()
        + h.event_count as usize * size_of::<FlightEventRow>()
        + h.warning_count as usize * size_of::<FlightWarningRow>();
    let values = (0..first.row_count as usize * n)
        .map(|i| read(answer, values_at + i * size_of::<f64>()))
        .collect();
    let events_at = rows_at + h.row_count as usize * size_of::<FlightRow>();
    let events = (0..first.event_count as usize)
        .map(|i| read(answer, events_at + i * size_of::<FlightEventRow>()))
        .collect();
    (rows, values, n, events)
}

#[test]
fn a_batch_reduces_the_expressions_its_single_flight_calculates_to_the_bit() {
    let dir = flights_dir();
    let mut checked = 0;
    let mut at_events = [0; 3];
    for name in recorded(&dir, ".model.bin") {
        let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
        let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
        let (rows, values, n, events) = first_branch(&astra_kernel::flight(&model, &options));
        if n == 0 {
            continue;
        }
        for kind in [
            REDUCE_MAX,
            REDUCE_MIN,
            REDUCE_FINAL,
            REDUCE_APOGEE,
            REDUCE_BURNOUT,
            REDUCE_DEPLOYMENT,
            REDUCE_SEPARATION,
        ] {
            let kinds = vec![kind; n];
            let want = reduce(&kinds, &rows, &values, &events);
            if kind >= REDUCE_BURNOUT && want.iter().any(|v| v.is_finite()) {
                at_events[(kind - REDUCE_BURNOUT) as usize] += 1;
            }
            let out = fly(&model, &mut samples_reducing(&[&options], &kinds));
            let row: BatchResultRow = read(&out, 0);
            assert_eq!(row.status, STATUS_OK, "{name}");
            assert_eq!(row.flown_again, 0, "{name}: flown again in full");
            for (k, w) in want.iter().enumerate() {
                let have: f64 = read(&out, size_of::<BatchResultRow>() + k * size_of::<f64>());
                assert_eq!(
                    have.to_bits(),
                    w.to_bits(),
                    "{name}: reduction {kind} of expression {k}"
                );
            }
            checked += n;
        }
    }
    assert!(checked > 0, "no recorded flight calculates expressions");
    // Each event-based reduction read a value in some recorded flight.
    assert!(
        at_events.iter().all(|&c| c > 0),
        "flights with a value at burnout, deployment, separation: {at_events:?}"
    );
}

fn flights_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/flights")
}

fn recorded(dir: &PathBuf, suffix: &str) -> Vec<String> {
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

#[test]
fn a_one_sample_batch_is_its_single_flights_summary_to_the_bit() {
    let dir = flights_dir();
    for name in recorded(&dir, ".model.bin") {
        let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
        let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
        let full = astra_kernel::flight(&model, &options);
        let want: FlightHeader = read(&full, 0);
        // A flight that calculates expressions reduces each, which leaves its other figures as they are.
        let reductions = vec![REDUCE_FINAL; want.expression_count as usize];
        let row: BatchResultRow = read(
            &fly(&model, &mut samples_reducing(&[&options], &reductions)),
            0,
        );
        assert_eq!(row.status, want.status, "{name}: status");
        assert_eq!(row.flown_again, 0, "{name}: flown again in full");
        let pairs = [
            (row.max_altitude, want.max_altitude),
            (row.max_velocity, want.max_velocity),
            (row.max_acceleration, want.max_acceleration),
            (row.max_mach, want.max_mach),
            (row.time_to_apogee, want.time_to_apogee),
            (row.flight_time, want.flight_time),
            (row.ground_hit_velocity, want.ground_hit_velocity),
            (row.launch_rod_velocity, want.launch_rod_velocity),
            (row.deployment_velocity, want.deployment_velocity),
            (row.optimum_delay, want.optimum_delay),
        ];
        for (i, (have, want)) in pairs.iter().enumerate() {
            assert_eq!(have.to_bits(), want.to_bits(), "{name}: figure {i}");
        }
    }
}

#[test]
fn a_batch_refuses_what_overruns_it_and_reports_a_bad_sample_in_its_row() {
    let dir = flights_dir();
    let model = std::fs::read(dir.join("a-simple-model-rocket.model.bin")).expect("model");
    let options = std::fs::read(dir.join("a-simple-model-rocket.options.bin")).expect("options");
    let mut buffer = samples(&[&options, &options[..8]]);
    let out = fly(&model, &mut buffer);
    let rows: Vec<BatchResultRow> = (0..2)
        .map(|i| read(&out, i * size_of::<BatchResultRow>()))
        .collect();
    assert_eq!(rows[0].status, STATUS_OK);
    assert_eq!(rows[1].status, astra_kernel::layout::STATUS_BAD_OPTIONS);
    // A model the sample names that the batch does not have.
    let model_at = size_of::<BatchHeader>() + size_of::<BatchModel>();
    buffer[model_at..model_at + 4].copy_from_slice(&7u32.to_le_bytes());
    let row: BatchResultRow = read(&fly(&model, &mut buffer), 0);
    assert_eq!(row.status, STATUS_BAD_INDEX);
    // Too little room for the answer, and a sample row past the end.
    assert_eq!(
        astra_kernel::batch(&model, &buffer, &mut [0u8; 8]),
        STATUS_SHORT_OUTPUT
    );
    let mut out = vec![0u8; 2 * size_of::<BatchResultRow>()];
    assert_eq!(
        astra_kernel::batch(&model, &buffer[..40], &mut out),
        STATUS_BAD_BATCH
    );
}

/// One golden line: each sample's status, whether any was flown again, the answer's hash.
fn line(name: &str, count: usize, out: &[u8]) -> String {
    let rows: Vec<BatchResultRow> = (0..count)
        .map(|i| read(out, i * size_of::<BatchResultRow>()))
        .collect();
    let statuses: Vec<String> = rows.iter().map(|r| r.status.to_string()).collect();
    format!(
        "{name} samples={} statuses={} flown_again={} fnv={:016x}",
        rows.len(),
        statuses.join(","),
        rows.iter().filter(|r| r.flown_again != 0).count(),
        fnv1a(out, count)
    )
}

#[test]
fn batches_match_their_golden() {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/batches");
    let mut out = String::new();
    for name in recorded(&dir, ".samples.bin") {
        let model = std::fs::read(dir.join(format!("{name}.models.bin"))).expect("models");
        let samples = std::fs::read(dir.join(format!("{name}.samples.bin"))).expect("samples");
        let h = read::<BatchHeader>(&samples, 0);
        let count = h.sample_count as usize;
        let size = astra_kernel::batch_size(count, h.expression_count as usize);
        let mut answer = vec![0u8; size.expect("a batch's size")];
        assert_eq!(
            astra_kernel::batch(&model, &samples, &mut answer),
            STATUS_OK
        );
        out.push_str(&line(&name, count, &answer));
        out.push('\n');
    }
    let golden = dir.join("golden.txt");
    if std::env::var("ASTRA_WRITE_GOLDEN").as_deref() == Ok("1") {
        std::fs::write(&golden, &out).expect("write golden.txt");
        return;
    }
    let want = std::fs::read_to_string(&golden)
        .unwrap_or_default()
        .replace("\r\n", "\n");
    assert_eq!(
        out, want,
        "a recorded batch moved: ASTRA_WRITE_GOLDEN=1 cargo test --test batch_golden after a deliberate change"
    );
}
