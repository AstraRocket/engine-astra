//! The integrator's own golden: each recorded flight in tests/flights (a model buffer and an options buffer the front
//! end compiled, written by web/tests/engine/astraFlight.kernel.test.ts) flown natively, its whole answer hashed and
//! held to the line in tests/flights/golden.txt. The web test flies the same buffers on the WASM build and must print
//! the same lines: the kernel's math is deterministic, so the two builds agree to the bit.
//!
//! The lines are `astra_kernel::golden`'s: the hash leaves out each point's computation time, a wall-clock reading.
//!
//! `ASTRA_WRITE_GOLDEN=1 cargo test --test flight_golden` rewrites golden.txt after a deliberate change.
use std::path::PathBuf;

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
        out.push_str(
            &astra_kernel::golden::flight_line(name, &astra_kernel::flight(&model, &options))
                .expect("a flight's answer"),
        );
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
