//! The lines the kernel's buffer goldens hold (tests/flights/golden.txt, tests/batches/golden.txt): how each recorded
//! flight or batch came out, and a hash of its whole answer. The native tests print them, and the host's tests have the
//! `.wasm` print them for the same buffers (api.rs, `flightGoldenLine` and `batchGoldenLine`): the kernel's math is
//! deterministic, so the two builds agree to the bit.
use crate::bytes::read_at;
use crate::layout::{
    BatchHeader, BatchResultRow, FlightBranchRow, FlightHeader, FlightRow, STATUS_OK,
};
use core::mem::{offset_of, size_of};

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0100_0000_01b3;

/// FNV-1a, 64 bits, over every byte of a flight's answer but each point's computation time (a wall-clock reading, which
/// no two runs agree on) and, when it flew, the header's failure weight (only a failed answer sets it).
fn flight_hash(bytes: &[u8], header: &FlightHeader) -> u64 {
    let rows =
        size_of::<FlightHeader>() + header.branch_count as usize * size_of::<FlightBranchRow>();
    let row = size_of::<FlightRow>();
    let end = rows + header.row_count as usize * row;
    let at = offset_of!(FlightRow, computation_time);
    let clock = at..at + size_of::<f64>();
    let weight = offset_of!(FlightHeader, failure_w);
    let weight = weight..weight + size_of::<f64>();
    let mut h = FNV_OFFSET;
    for (i, b) in bytes.iter().enumerate() {
        if header.status == STATUS_OK
            && (weight.contains(&i)
                || ((rows..end).contains(&i) && clock.contains(&((i - rows) % row))))
        {
            continue;
        }
        h ^= u64::from(*b);
        h = h.wrapping_mul(FNV_PRIME);
    }
    h
}

/// A flight's line: how it ended, its branch, row, event and warning counts, its apogee's bits and the answer's hash.
pub fn flight_line(name: &str, answer: &[u8]) -> Result<String, String> {
    let h: FlightHeader = read_at(answer, 0).ok_or_else(|| format!("{name}: short answer"))?;
    Ok(format!(
        "{name} status={} end={} branches={} rows={} events={} warnings={} apogee={:016x} fnv={:016x}",
        h.status,
        h.end,
        h.branch_count,
        h.row_count,
        h.event_count,
        h.warning_count,
        h.max_altitude.to_bits(),
        flight_hash(answer, &h)
    ))
}

/// FNV-1a, 64 bits, over every byte of a batch's answer but the failure weight of each of its `count` rows that flew.
fn batch_hash(bytes: &[u8], count: usize) -> u64 {
    let row = size_of::<BatchResultRow>();
    let at = offset_of!(BatchResultRow, failure_w);
    let weight = at..at + size_of::<f64>();
    let mut h = FNV_OFFSET;
    for (i, b) in bytes.iter().enumerate() {
        if i < count * row
            && weight.contains(&(i % row))
            && read_at::<BatchResultRow>(bytes, i / row * row)
                .is_some_and(|r| r.status == STATUS_OK)
        {
            continue;
        }
        h ^= u64::from(*b);
        h = h.wrapping_mul(FNV_PRIME);
    }
    h
}

/// A recorded batch flown: its sample count and the runner's answer; Err for buffers the runner refuses.
pub fn fly_batch(models: &[u8], samples: &[u8]) -> Result<(usize, Vec<u8>), String> {
    let h: BatchHeader = read_at(samples, 0).ok_or("a batch too short for its header")?;
    let count = h.sample_count as usize;
    let size = crate::batch_size(count, h.expression_count as usize).ok_or("a batch too large")?;
    let mut answer = vec![0u8; size];
    match crate::batch(models, samples, &mut answer) {
        STATUS_OK => Ok((count, answer)),
        status => Err(format!(
            "the batch runner refused the buffers (status {status})"
        )),
    }
}

/// A batch's line: each sample's status, how many were flown again, the answer's hash.
pub fn batch_line(name: &str, count: usize, answer: &[u8]) -> String {
    let rows: Vec<BatchResultRow> = (0..count)
        .filter_map(|i| read_at(answer, i * size_of::<BatchResultRow>()))
        .collect();
    let statuses: Vec<String> = rows.iter().map(|r| r.status.to_string()).collect();
    format!(
        "{name} samples={} statuses={} flown_again={} fnv={:016x}",
        rows.len(),
        statuses.join(","),
        rows.iter().filter(|r| r.flown_again != 0).count(),
        batch_hash(answer, count)
    )
}
