//! The integrator's own golden: each recorded flight in tests/flights (a model buffer and an options buffer the front
//! end compiled, written by web/tests/engine/astraFlight.kernel.test.ts) flown natively, its whole answer hashed and
//! held to the line in tests/flights/golden.txt. The web test flies the same buffers on the WASM build and must print
//! the same lines: the kernel's math is deterministic, so the two builds agree to the bit.
//!
//! Every point's computation time is left out of the hash: it is a wall-clock reading, which no two runs agree on. So is
//! the header's failure weight in an answer that flew: only a failed answer sets it, and the lines hold every other
//! byte.
//!
//! `ASTRA_WRITE_GOLDEN=1 cargo test --test flight_golden` rewrites golden.txt after a deliberate change.
use astra_kernel::layout::{FlightBranchRow, FlightHeader, FlightRow, STATUS_OK};
use core::mem::offset_of;
use std::path::PathBuf;

/// FNV-1a, 64 bits, over every byte of the answer but each point's computation time and, when it flew, the header's
/// failure weight.
fn fnv1a(bytes: &[u8], header: &FlightHeader) -> u64 {
    let rows =
        size_of::<FlightHeader>() + header.branch_count as usize * size_of::<FlightBranchRow>();
    let row = size_of::<FlightRow>();
    let end = rows + header.row_count as usize * row;
    let at = offset_of!(FlightRow, computation_time);
    let clock = at..at + size_of::<f64>();
    let weight = offset_of!(FlightHeader, failure_w);
    let weight = weight..weight + size_of::<f64>();
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for (i, b) in bytes.iter().enumerate() {
        if header.status == STATUS_OK
            && (weight.contains(&i)
                || ((rows..end).contains(&i) && clock.contains(&((i - rows) % row))))
        {
            continue;
        }
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// One golden line: how the flight ended, its branch, row, event and warning counts, its apogee's bits and the answer's
/// hash.
fn line(name: &str, bytes: &[u8]) -> String {
    assert!(
        bytes.len() >= size_of::<FlightHeader>(),
        "{name}: short answer"
    );
    // SAFETY: the answer holds at least its header; read_unaligned needs no alignment.
    let h = unsafe { core::ptr::read_unaligned(bytes.as_ptr().cast::<FlightHeader>()) };
    format!(
        "{name} status={} end={} branches={} rows={} events={} warnings={} apogee={:016x} fnv={:016x}",
        h.status,
        h.end,
        h.branch_count,
        h.row_count,
        h.event_count,
        h.warning_count,
        h.max_altitude.to_bits(),
        fnv1a(bytes, &h)
    )
}

#[test]
fn flights_match_their_golden() {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/flights");
    let mut names: Vec<String> = std::fs::read_dir(&dir)
        .expect("tests/flights")
        .filter_map(|e| {
            let f = e.ok()?.file_name().into_string().ok()?;
            f.strip_suffix(".model.bin").map(str::to_string)
        })
        .collect();
    names.sort();
    assert!(!names.is_empty(), "no recorded flights in tests/flights");
    let mut out = String::new();
    for name in &names {
        let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
        let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
        out.push_str(&line(name, &astra_kernel::flight(&model, &options)));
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
        "a recorded flight moved: ASTRA_WRITE_GOLDEN=1 cargo test --test flight_golden after a deliberate change"
    );
}
