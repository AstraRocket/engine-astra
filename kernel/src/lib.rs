//! The astra kernel (docs/ENGINE_PROPOSAL.md, "Inside astra"): the shared buffer layout, memory the front end can
//! write into, a check that a model buffer arrived intact, and the aerodynamic terms evaluated over a compiled model
//! (CP and CNa, the aero sweep, the worst roll angle, the aero tables), the motors with the mass model that moves
//! with them, a flight to the ground, staging, recovery, tumbling and warnings included, every branch recorded in
//! full, and the batch runner, which flies many samples of one compiled design for their summary figures alone.

pub(crate) mod aero;
pub(crate) mod bytes;
pub mod layout;
pub mod sim;

use bytes::{read_at, read_rows, slice_at, write_at};
use core::mem::size_of;
use layout::{
    AeroResult, BatchHeader, BatchModel, BatchResultRow, BatchSample, CheckResult, LAYOUT_VERSION,
    MODEL_MAGIC, ModelHeader, ReplayHeader, STATUS_BAD_BATCH, STATUS_BAD_INDEX, STATUS_BAD_MAGIC,
    STATUS_BAD_VERSION, STATUS_OK, STATUS_SHORT_OUTPUT, STATUS_TOO_SHORT, SweepPartResult,
    SweepPoint, SweepPointResult, SweepRequest, SweepResult,
};
use std::alloc::{Layout, alloc, dealloc, handle_alloc_error};

/// Every buffer is 8-byte aligned so its `f64` fields can be read in place.
const BUFFER_ALIGN: usize = 8;

/// None for a size no allocation can have (past `isize::MAX` once aligned).
fn buffer_layout(size: usize) -> Option<Layout> {
    Layout::from_size_align(size.max(1), BUFFER_ALIGN).ok()
}

/// The layout this kernel was built for; the front end refuses a kernel that disagrees with its generated layout.
#[unsafe(no_mangle)]
pub extern "C" fn astra_layout_version() -> u32 {
    LAYOUT_VERSION
}

/// Memory for the front end to write a buffer into. Free it with `astra_free` and the same size. A null pointer for a
/// size no allocation can have; memory the kernel cannot grow to is a trap (`handle_alloc_error`), never a null
/// pointer the caller might write through.
#[unsafe(no_mangle)]
pub extern "C" fn astra_alloc(size: usize) -> *mut u8 {
    let Some(layout) = buffer_layout(size) else {
        return core::ptr::null_mut();
    };
    // SAFETY: the layout has a non-zero size.
    let ptr = unsafe { alloc(layout) };
    if ptr.is_null() {
        handle_alloc_error(layout);
    }
    ptr
}

/// # Safety
/// `ptr` must come from `astra_alloc(size)` with this same `size`, and must not be used again. A null `ptr` is
/// ignored.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_free(ptr: *mut u8, size: usize) {
    // A size astra_alloc refused has no allocation behind it.
    let Some(layout) = buffer_layout(size) else {
        return;
    };
    if ptr.is_null() {
        return;
    }
    // SAFETY: the caller's contract above.
    unsafe { dealloc(ptr, layout) }
}

/// Bytes in front of every answer the kernel allocates itself (`astra_flight`, `astra_expression_replay`): the
/// answer's length, which `astra_answer_size` reports and `astra_free_answer` frees by, so the front end never restates
/// a size the kernel computed.
const ANSWER_PREFIX: usize = 8;

/// An answer copied into kernel memory behind its length; null when no allocation can hold it.
fn answer(bytes: &[u8]) -> *mut u8 {
    let Some(total) = bytes.len().checked_add(ANSWER_PREFIX) else {
        return core::ptr::null_mut();
    };
    let base = astra_alloc(total);
    if base.is_null() {
        return base;
    }
    // SAFETY: astra_alloc returned `total` bytes, 8-byte aligned: room for the length, then for exactly these bytes.
    unsafe {
        base.cast::<usize>().write(bytes.len());
        let ptr = base.add(ANSWER_PREFIX);
        core::ptr::copy_nonoverlapping(bytes.as_ptr(), ptr, bytes.len());
        ptr
    }
}

/// The length of an answer `astra_flight` or `astra_expression_replay` returned.
///
/// # Safety
/// `ptr` must be a non-null answer from one of them that has not been freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_answer_size(ptr: *const u8) -> usize {
    // SAFETY: the caller's contract above; `answer` wrote the length just before the answer.
    unsafe { ptr.sub(ANSWER_PREFIX).cast::<usize>().read() }
}

/// Frees an answer `astra_flight` or `astra_expression_replay` returned, by the length the kernel stored with it. A
/// null `ptr` is ignored.
///
/// # Safety
/// `ptr` must be null, or an answer from one of them that has not been freed, and must not be used again.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_free_answer(ptr: *mut u8) {
    if ptr.is_null() {
        return;
    }
    // SAFETY: the caller's contract above; `answer` allocated the length and the answer together.
    unsafe {
        let base = ptr.sub(ANSWER_PREFIX);
        let size = base.cast::<usize>().read();
        astra_free(base, size + ANSWER_PREFIX);
    }
}

/// Reads a model header and reports what arrived.
pub fn check_model(bytes: &[u8]) -> CheckResult {
    let Some(h) = read_at::<ModelHeader>(bytes, 0) else {
        return CheckResult {
            status: STATUS_TOO_SHORT,
            ..CheckResult::default()
        };
    };
    let status = if h.magic != MODEL_MAGIC {
        STATUS_BAD_MAGIC
    } else if h.layout_version != LAYOUT_VERSION {
        STATUS_BAD_VERSION
    } else {
        STATUS_OK
    };
    CheckResult {
        status,
        layout_version: h.layout_version,
        component_count: h.component_count,
        stage_count: h.stage_count,
        reference_length: h.reference_length,
        reference_area: h.reference_area,
        instance_count: h.instance_count,
        body_count: h.body_count,
        fin_count: h.fin_count,
        tube_fin_count: h.tube_fin_count,
    }
}

/// A model buffer's tables, or the status that refuses it.
fn read_model(bytes: &[u8]) -> Result<aero::Model, u32> {
    let checked = check_model(bytes);
    if checked.status != STATUS_OK {
        return Err(checked.status);
    }
    let header = read_at::<ModelHeader>(bytes, 0).ok_or(STATUS_TOO_SHORT)?;
    let model = aero::Model::read(header, bytes).ok_or(STATUS_TOO_SHORT)?;
    if !model.valid() {
        return Err(STATUS_BAD_INDEX);
    }
    Ok(model.with_body_reference())
}

/// A model buffer's aero tables and its motor tables, or the status that refuses it.
fn read_motor_model(bytes: &[u8]) -> Result<(aero::Model, sim::motor::MotorModel), u32> {
    let model = read_model(bytes)?;
    let motors = sim::motor::MotorModel::read(&model, bytes).ok_or(STATUS_TOO_SHORT)?;
    if !motors.valid(&model) {
        return Err(STATUS_BAD_INDEX);
    }
    Ok((model, motors))
}

/// The motor timeline of a model buffer (sim::motor::run_timeline from launch to the last motor event), one
/// MotorTimelineRow per motor into `out`.
pub fn motor_timeline(bytes: &[u8], out: &mut [u8]) -> u32 {
    let (model, motors) = match read_motor_model(bytes) {
        Ok(m) => m,
        Err(status) => return status,
    };
    let row = size_of::<layout::MotorTimelineRow>();
    if bytes::rows_end(0, motors.motors.len(), row).is_none_or(|size| out.len() < size) {
        return STATUS_SHORT_OUTPUT;
    }
    let mut set = sim::motor::MotorSet::new(&model, &motors);
    sim::motor::run_timeline(&mut set, f64::INFINITY);
    for (i, s) in set.states.iter().enumerate() {
        let timeline = layout::MotorTimelineRow {
            ignition: s.ignition_time,
            burnout: s.cutoff_time,
            ejection: s.ejection_time,
        };
        write_at(out, i * row, timeline);
    }
    STATUS_OK
}

/// # Safety
/// `model` must address `len` bytes and `out` `out_len` writable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_motor_timeline(
    model: *const u8,
    len: usize,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        motor_timeline(
            core::slice::from_raw_parts(model, len),
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

/// A flight buffer's stage sets: the launch configuration's model, then the `stage_set_count` its header names, each
/// read as a model with its flight tables and holding its structure.
fn read_stage_sets(bytes: &[u8]) -> Result<Vec<sim::flight::StageSet>, u32> {
    let (model, tables) = read_motor_model(bytes)?;
    let count = model.header.stage_set_count as usize;
    let mut at = tables.end;
    let mut sets = vec![sim::flight::StageSet { model, tables }];
    for _ in 0..count {
        let rest = bytes.get(at..).ok_or(STATUS_TOO_SHORT)?;
        let (model, tables) = read_motor_model(rest)?;
        at += tables.end;
        sets.push(sim::flight::StageSet { model, tables });
    }
    let motors = sets[0].tables.motors.len();
    let stages = sets[0].tables.stages.len();
    let consistent = sets.iter().all(|s| {
        !s.tables.mass_bodies.is_empty()
            && s.tables.motors.len() == motors
            && s.tables.stages.len() == stages
            && s.tables
                .recovery
                .iter()
                .all(|r| (r.id as usize) < sets[0].tables.recovery.len())
    });
    if !consistent {
        return Err(STATUS_BAD_INDEX);
    }
    Ok(sets)
}

/// A flight's answer as bytes: FlightHeader, then a FlightBranchRow per branch, every branch's FlightRow rows, every
/// branch's FlightEventRow rows, the FlightWarningRow rows, and every branch's expression values (the header's
/// expression count of `f64` per row); a header alone, with the status, for a refused model or options or a flight
/// that failed.
pub fn flight(model: &[u8], options: &[u8]) -> Vec<u8> {
    let refused = |header: layout::FlightHeader| {
        let mut out = vec![0u8; size_of::<layout::FlightHeader>()];
        write_at(&mut out, 0, header);
        out
    };
    let sets = match read_stage_sets(model) {
        Ok(s) => s,
        Err(status) => return refused(sim::flight::Refused::status(status).header()),
    };
    let record = match sim::flight::fly(&sets, options) {
        Ok(r) => r,
        Err(r) => return refused(r.header()),
    };
    let head = size_of::<layout::FlightHeader>();
    let branch = size_of::<layout::FlightBranchRow>();
    let row = size_of::<layout::FlightRow>();
    let event = size_of::<layout::FlightEventRow>();
    let warning = size_of::<layout::FlightWarningRow>();
    let h = &record.header;
    let size = head
        + record.branches.len() * branch
        + h.row_count as usize * row
        + h.event_count as usize * event
        + record.warnings.len() * warning
        + h.row_count as usize * record.expression_count * size_of::<f64>();
    let mut out = vec![0u8; size];
    write_at(&mut out, 0, record.header);
    let mut at = head;
    for b in &record.branches {
        let r = layout::FlightBranchRow {
            stage: b.stage,
            end: b.end,
            abort_cause: b.abort_cause,
            row_count: b.rows.len() as u32,
            event_count: b.events.len() as u32,
            expressions: u32::from(b.expressions),
            end_time: b.end_time,
        };
        write_at(&mut out, at, r);
        at += branch;
    }
    for r in record.branches.iter().flat_map(|b| &b.rows) {
        write_at(&mut out, at, *r);
        at += row;
    }
    for e in record.branches.iter().flat_map(|b| &b.events) {
        write_at(&mut out, at, *e);
        at += event;
    }
    for w in &record.warnings {
        write_at(&mut out, at, *w);
        at += warning;
    }
    for v in record.branches.iter().flat_map(|b| &b.values) {
        write_at(&mut out, at, *v);
        at += size_of::<f64>();
    }
    out
}

/// A recorded branch replayed through the custom expressions an options buffer carries (sim::expressions::replay):
/// `rows` holds `count` FlightRow rows then `count` ReplayPoint rows. The answer is a ReplayHeader (whether the
/// listener ran at all, the expressions' count), then their values, that count per row; empty for a refused buffer.
pub fn expression_replay(options: &[u8], rows: &[u8], count: usize) -> Vec<u8> {
    let Ok(settings) = sim::flight::Settings::read(options) else {
        return Vec::new();
    };
    let Some(program) = settings.expressions else {
        return Vec::new();
    };
    let Some(flight_rows) = read_rows::<layout::FlightRow>(rows, 0, count) else {
        return Vec::new();
    };
    // The rows fit, so their end does not overflow.
    let points_at = count * size_of::<layout::FlightRow>();
    let Some(points) = read_rows::<layout::ReplayPoint>(rows, points_at, count) else {
        return Vec::new();
    };
    let (values, ran) = sim::expressions::replay(
        program,
        settings.time_step,
        settings.random_seed,
        &flight_rows,
        &points,
    );
    let head = size_of::<ReplayHeader>();
    let mut out = vec![0u8; head + values.len() * size_of::<f64>()];
    let header = ReplayHeader {
        ran: u32::from(ran),
        expression_count: (values.len() / count.max(1)) as u32,
    };
    write_at(&mut out, 0, header);
    for (i, v) in values.iter().enumerate() {
        write_at(&mut out, head + i * size_of::<f64>(), *v);
    }
    out
}

/// Replays a branch (`expression_replay`) and returns its answer in kernel memory, which the caller reads
/// `astra_answer_size` bytes of and frees with `astra_free_answer`; a null pointer for a refused buffer.
///
/// # Safety
/// `options` must address `options_len` bytes and `rows` `rows_len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_expression_replay(
    options: *const u8,
    options_len: usize,
    rows: *const u8,
    rows_len: usize,
    count: usize,
) -> *mut u8 {
    // SAFETY: the caller's contract above.
    let bytes = unsafe {
        expression_replay(
            core::slice::from_raw_parts(options, options_len),
            core::slice::from_raw_parts(rows, rows_len),
            count,
        )
    };
    if bytes.is_empty() {
        return core::ptr::null_mut();
    }
    answer(&bytes)
}

/// Flies a flight buffer (the stage sets' models) under an options buffer (FlightOptions and its levels) and returns
/// the answer `flight` describes in kernel memory, which the caller reads `astra_answer_size` bytes of and frees with
/// `astra_free_answer`.
///
/// # Safety
/// `model` must address `len` bytes and `options` `options_len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_flight(
    model: *const u8,
    len: usize,
    options: *const u8,
    options_len: usize,
) -> *mut u8 {
    // SAFETY: the caller's contract above.
    let bytes = unsafe {
        flight(
            core::slice::from_raw_parts(model, len),
            core::slice::from_raw_parts(options, options_len),
        )
    };
    answer(&bytes)
}

/// Bytes a batch's answer needs: a BatchResultRow per sample, then each sample's expression figures.
pub fn batch_size(samples: usize, expressions: usize) -> Option<usize> {
    let rows = samples.checked_mul(size_of::<BatchResultRow>())?;
    let figures = samples
        .checked_mul(expressions)?
        .checked_mul(size_of::<f64>())?;
    rows.checked_add(figures)
}

/// A batch: every sample in the samples buffer flown on its model from the models buffer (sim::batch), one
/// BatchResultRow per sample into `out`, in order, then each sample's expression figures. A sample whose model or
/// options the kernel refuses reports that status in its row and the rest still fly. STATUS_BAD_BATCH for a samples
/// buffer whose counts or rows overrun it, STATUS_SHORT_OUTPUT for an output shorter than its answer.
pub fn batch(models: &[u8], samples: &[u8], out: &mut [u8]) -> u32 {
    let Some(h) = read_at::<BatchHeader>(samples, 0) else {
        return STATUS_BAD_BATCH;
    };
    let (count, model_count) = (h.sample_count as usize, h.model_count as usize);
    let expressions = h.expression_count as usize;
    let row = size_of::<BatchResultRow>();
    if batch_size(count, expressions).is_none_or(|size| out.len() < size) {
        return STATUS_SHORT_OUTPUT;
    }
    // Each table is checked to fit before it is read, so the next one's offset does not overflow.
    let models_at = size_of::<BatchHeader>();
    let Some(model_rows) = read_rows::<BatchModel>(samples, models_at, model_count) else {
        return STATUS_BAD_BATCH;
    };
    let entries: Option<Vec<&[u8]>> = model_rows
        .iter()
        .map(|m| slice_at(models, m.offset as usize, m.length as usize))
        .collect();
    let Some(entries) = entries else {
        return STATUS_BAD_BATCH;
    };
    let samples_at = models_at + model_count * size_of::<BatchModel>();
    let Some(sample_rows) = read_rows::<BatchSample>(samples, samples_at, count) else {
        return STATUS_BAD_BATCH;
    };
    let rows: Option<Vec<_>> = sample_rows
        .iter()
        .map(|s| {
            let options = slice_at(
                samples,
                s.options_offset as usize,
                s.options_length as usize,
            )?;
            let probe = slice_at(samples, s.probe_offset as usize, s.probe_length as usize)?;
            Some((
                s.model as usize,
                options,
                (s.probe_length > 0).then_some(probe),
            ))
        })
        .collect();
    let Some(rows) = rows else {
        return STATUS_BAD_BATCH;
    };
    let reductions_at = samples_at + count * size_of::<BatchSample>();
    let Some(reductions) = read_rows::<u32>(samples, reductions_at, expressions) else {
        return STATUS_BAD_BATCH;
    };
    if reductions.iter().any(|&r| r > layout::REDUCE_SEPARATION) {
        return STATUS_BAD_BATCH;
    }
    // Each model's stage sets are read once, when a sample first flies it.
    let mut sets: Vec<Option<Result<Vec<sim::flight::StageSet>, u32>>> =
        (0..model_count).map(|_| None).collect();
    let refused = |status: u32| {
        (
            sim::batch::refused(&sim::flight::Refused::status(status)),
            vec![f64::NAN; expressions],
        )
    };
    let figures_at = count * row;
    for (i, (model, options, probe)) in rows.into_iter().enumerate() {
        let (result, figures) = match sets.get_mut(model) {
            None => refused(STATUS_BAD_INDEX),
            Some(slot) => match slot.get_or_insert_with(|| read_stage_sets(entries[model])) {
                Ok(read) => sim::batch::sample(read, options, probe, h.metrics, &reductions),
                Err(status) => refused(*status),
            },
        };
        write_at(out, i * row, result);
        for (k, v) in figures.iter().enumerate() {
            write_at(
                out,
                figures_at + (i * expressions + k) * size_of::<f64>(),
                *v,
            );
        }
    }
    STATUS_OK
}

/// Flies a batch (`batch`): the models buffer, the samples buffer and an output of one BatchResultRow per sample.
///
/// # Safety
/// `models`, `samples` and `out` must address `models_len`, `samples_len` and `out_len` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_batch(
    models: *const u8,
    models_len: usize,
    samples: *const u8,
    samples_len: usize,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        batch(
            core::slice::from_raw_parts(models, models_len),
            core::slice::from_raw_parts(samples, samples_len),
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

/// Bytes a motor evaluation's output needs for this many motors and placements.
pub fn motor_eval_size(motors: usize, placements: usize) -> usize {
    size_of::<layout::MotorEvalResult>()
        + motors * size_of::<layout::MotorEvalRow>()
        + placements * size_of::<layout::PlacementEvalRow>()
}

/// The motors and the rocket of a model buffer at a time (s) on its motor timeline, with the air pressure (Pa) the
/// thrust is corrected for: MotorEvalResult, then a MotorEvalRow per motor and a PlacementEvalRow per placement.
pub fn motor_eval(bytes: &[u8], time: f64, pressure: f64, out: &mut [u8]) -> u32 {
    let (model, motors) = match read_motor_model(bytes) {
        Ok(m) => m,
        Err(status) => {
            if out.len() >= size_of::<layout::MotorEvalResult>() {
                write_at(
                    out,
                    0,
                    layout::MotorEvalResult {
                        status,
                        ..layout::MotorEvalResult::default()
                    },
                );
            }
            return status;
        }
    };
    if motors.mass_bodies.is_empty() {
        return STATUS_BAD_INDEX;
    }
    let (n, p) = (motors.motors.len(), motors.placements.len());
    if out.len() < motor_eval_size(n, p) {
        return STATUS_SHORT_OUTPUT;
    }
    let mut set = sim::motor::MotorSet::new(&model, &motors);
    sim::motor::run_timeline(&mut set, time);
    let thrust = set.thrust(time);
    let (thrust_force, thrust_correction) = set.thrust_force(time, pressure);
    let (rocket, motor) = set.rocket_mass(time);
    write_at(
        out,
        0,
        layout::MotorEvalResult {
            status: STATUS_OK,
            motor_count: n as u32,
            placement_count: p as u32,
            reserved: 0,
            thrust,
            nozzle_area: set.nozzle_exit_area(),
            thrust_correction,
            thrust_force,
            motor_x: motor.cm.x,
            motor_y: motor.cm.y,
            motor_z: motor.cm.z,
            motor_mass: motor.cm.w,
            motor_ixx: motor.ixx,
            motor_iyy: motor.iyy,
            x: rocket.cm.x,
            y: rocket.cm.y,
            z: rocket.cm.z,
            mass: rocket.cm.w,
            ixx: rocket.ixx,
            iyy: rocket.iyy,
            jet_damping: set.jet_damping(time, rocket.cm.x),
        },
    );
    let mut at = size_of::<layout::MotorEvalResult>();
    for i in 0..n {
        let (each_mass, each_cm_x) = set.each_mass(i, time);
        let row = layout::MotorEvalRow {
            state: set.states[i].state.code(),
            active: u32::from(set.is_active(i)),
            motor_time: set.states[i].motor_time(time),
            thrust: set.motor_thrust(i, time),
            each_mass,
            each_cm_x,
        };
        write_at(out, at, row);
        at += size_of::<layout::MotorEvalRow>();
    }
    set.for_each_cluster(time, |k, cm| {
        let row = layout::PlacementEvalRow {
            x: cm.x,
            y: cm.y,
            z: cm.z,
            mass: cm.w,
        };
        write_at(out, at + k * size_of::<layout::PlacementEvalRow>(), row);
    });
    STATUS_OK
}

/// # Safety
/// `model` must address `len` bytes and `out` `out_len` writable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_motor_eval(
    model: *const u8,
    len: usize,
    time: f64,
    pressure: f64,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        motor_eval(
            core::slice::from_raw_parts(model, len),
            time,
            pressure,
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

/// The whole rocket's CP, CNa and CN for a model buffer at a Mach number, angle of attack (rad) and roll angle (rad).
pub fn aero_forces(bytes: &[u8], mach: f64, aoa: f64, theta: f64) -> AeroResult {
    match read_model(bytes) {
        Ok(model) => aero::rocket_forces(&model, mach, aoa, theta),
        Err(status) => AeroResult {
            status,
            ..AeroResult::default()
        },
    }
}

/// Bytes a sweep's output needs for this many points and parts; None past what a buffer can hold.
pub fn sweep_output_size(points: usize, parts: usize) -> Option<usize> {
    let totals = bytes::rows_end(
        size_of::<SweepResult>(),
        points,
        size_of::<SweepPointResult>(),
    )?;
    bytes::rows_end(
        totals,
        points.checked_mul(parts)?,
        size_of::<SweepPartResult>(),
    )
}

/// The aero sweep of a model buffer over a request buffer (SweepRequest and its points), written into `out`:
/// SweepResult, the points' SweepPointResult rows, then every point's SweepPartResult rows, part by part.
pub fn aero_sweep(model: &[u8], request: &[u8], out: &mut [u8]) -> u32 {
    let status = match read_model(model) {
        Ok(m) => {
            let req = read_at::<SweepRequest>(request, 0);
            let n = req.map_or(0, |r| r.point_count as usize);
            let points = read_rows::<SweepPoint>(request, size_of::<SweepRequest>(), n);
            let fits = sweep_output_size(n, m.parts.len()).is_some_and(|size| out.len() >= size);
            match (req, points) {
                (Some(req), Some(points)) if fits => {
                    let angles = aero::sweep::SweepAngles {
                        aoa: req.aoa,
                        theta: req.theta,
                        roll_rate: req.roll_rate,
                    };
                    let (totals, rows) = aero::sweep::sweep(&m, &points, angles);
                    let mut at = size_of::<SweepResult>();
                    for t in totals {
                        write_at(out, at, t);
                        at += size_of::<SweepPointResult>();
                    }
                    for r in rows {
                        write_at(out, at, r);
                        at += size_of::<SweepPartResult>();
                    }
                    write_at(
                        out,
                        0,
                        SweepResult {
                            status: STATUS_OK,
                            point_count: n as u32,
                            part_count: m.parts.len() as u32,
                            reserved: 0,
                        },
                    );
                    return STATUS_OK;
                }
                _ => STATUS_SHORT_OUTPUT,
            }
        }
        Err(status) => status,
    };
    if out.len() >= size_of::<SweepResult>() {
        write_at(
            out,
            0,
            SweepResult {
                status,
                ..SweepResult::default()
            },
        );
    }
    status
}

/// # Safety
/// `model`, `request` and `out` must point to `model_len`, `request_len` and `out_len` bytes, `out` writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_aero_sweep(
    model: *const u8,
    model_len: usize,
    request: *const u8,
    request_len: usize,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        aero_sweep(
            core::slice::from_raw_parts(model, model_len),
            core::slice::from_raw_parts(request, request_len),
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

fn read_grid(grid: &[u8]) -> Option<(Vec<f64>, Vec<f64>)> {
    let g = read_at::<layout::TableGrid>(grid, 0)?;
    let (m, a) = (g.mach_count as usize, g.aoa_count as usize);
    if m == 0 || a == 0 {
        return None;
    }
    let mut machs = read_rows::<f64>(grid, size_of::<layout::TableGrid>(), m.checked_add(a)?)?;
    let aoas = machs.split_off(m);
    Some((machs, aoas))
}

/// Bytes a table of these Mach numbers and angles holds, a TableRow per pair; None past what a buffer can hold.
fn table_size(machs: &[f64], aoas: &[f64]) -> Option<usize> {
    bytes::rows_end(
        0,
        machs.len().checked_mul(aoas.len())?,
        size_of::<layout::TableRow>(),
    )
}

/// Tabulates a model buffer over a grid buffer (TableGrid, Mach numbers, angles), writing `mach_count x aoa_count`
/// TableRow rows, Mach-major, into `out`.
pub fn aero_table(model: &[u8], grid: &[u8], out: &mut [u8]) -> u32 {
    let m = match read_model(model) {
        Ok(m) => m,
        Err(status) => return status,
    };
    let Some((machs, aoas)) = read_grid(grid) else {
        return STATUS_SHORT_OUTPUT;
    };
    if table_size(&machs, &aoas).is_none_or(|size| out.len() < size) {
        return STATUS_SHORT_OUTPUT;
    }
    let table = aero::table::AeroTable::build(&m, machs, aoas);
    for (i, row) in table.rows.iter().enumerate() {
        write_at(out, i * size_of::<layout::TableRow>(), *row);
    }
    STATUS_OK
}

/// # Safety
/// The pointers must address `model_len`, `grid_len` and `out_len` bytes, `out` writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_aero_table(
    model: *const u8,
    model_len: usize,
    grid: *const u8,
    grid_len: usize,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        aero_table(
            core::slice::from_raw_parts(model, model_len),
            core::slice::from_raw_parts(grid, grid_len),
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

/// Interpolates a table (its grid buffer and its rows) at a Mach number and angle (rad) into `out`.
pub fn aero_table_lookup(grid: &[u8], rows: &[u8], mach: f64, aoa: f64, out: &mut [u8]) -> u32 {
    let Some((machs, aoas)) = read_grid(grid) else {
        return STATUS_SHORT_OUTPUT;
    };
    if out.len() < size_of::<layout::TableRow>() || table_size(&machs, &aoas).is_none() {
        return STATUS_SHORT_OUTPUT;
    }
    // The table's size did not overflow, so neither does its row count.
    let Some(rows) = read_rows(rows, 0, machs.len() * aoas.len()) else {
        return STATUS_SHORT_OUTPUT;
    };
    let table = aero::table::AeroTable { machs, aoas, rows };
    write_at(out, 0, table.lookup(mach, aoa));
    STATUS_OK
}

/// # Safety
/// The pointers must address `grid_len`, `rows_len` and `out_len` bytes, `out` writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_aero_table_lookup(
    grid: *const u8,
    grid_len: usize,
    rows: *const u8,
    rows_len: usize,
    mach: f64,
    aoa: f64,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        aero_table_lookup(
            core::slice::from_raw_parts(grid, grid_len),
            core::slice::from_raw_parts(rows, rows_len),
            mach,
            aoa,
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

/// Direct evaluation of a model buffer at a Mach number and angle (rad), what a table node holds, into `out`.
pub fn aero_point(model: &[u8], mach: f64, aoa: f64, out: &mut [u8]) -> u32 {
    let m = match read_model(model) {
        Ok(m) => m,
        Err(status) => return status,
    };
    if out.len() < size_of::<layout::TableRow>() {
        return STATUS_SHORT_OUTPUT;
    }
    let mut noses: Vec<_> = (0..m.bodies.len()).map(|_| None).collect();
    write_at(out, 0, aero::table::direct(&m, mach, aoa, &mut noses));
    STATUS_OK
}

/// # Safety
/// `model` must address `len` bytes and `out` `out_len` writable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_aero_point(
    model: *const u8,
    len: usize,
    mach: f64,
    aoa: f64,
    out: *mut u8,
    out_len: usize,
) -> u32 {
    // SAFETY: the caller's contract above.
    unsafe {
        aero_point(
            core::slice::from_raw_parts(model, len),
            mach,
            aoa,
            core::slice::from_raw_parts_mut(out, out_len),
        )
    }
}

/// The standard atmosphere's pressure (Pa) at an altitude (m), as ExtendedISAModel samples it.
#[unsafe(no_mangle)]
pub extern "C" fn astra_standard_pressure(altitude: f64) -> f64 {
    aero::atmosphere::standard_atmosphere(altitude).pressure
}

/// getWorstCP's roll angle (rad) for a model buffer at a Mach number and angle of attack (rad); NaN for a refused
/// buffer.
pub fn worst_theta(bytes: &[u8], mach: f64, aoa: f64) -> f64 {
    match read_model(bytes) {
        Ok(model) => aero::sweep::worst_theta(&model, mach, aoa),
        Err(_) => f64::NAN,
    }
}

/// # Safety
/// `model` must point to `len` readable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_worst_theta(
    model: *const u8,
    len: usize,
    mach: f64,
    aoa: f64,
) -> f64 {
    // SAFETY: the caller's contract above.
    worst_theta(
        unsafe { core::slice::from_raw_parts(model, len) },
        mach,
        aoa,
    )
}

/// # Safety
/// `model` must point to `len` readable bytes and `out` to a writable, 8-byte aligned `AeroResult`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_aero_forces(
    model: *const u8,
    len: usize,
    mach: f64,
    aoa: f64,
    theta: f64,
    out: *mut AeroResult,
) -> u32 {
    // SAFETY: the caller's contract above.
    let result = aero_forces(
        unsafe { core::slice::from_raw_parts(model, len) },
        mach,
        aoa,
        theta,
    );
    unsafe { out.write(result) };
    result.status
}

/// # Safety
/// `model` must point to `len` readable bytes and `out` to a writable, 8-byte aligned `CheckResult`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn astra_check_model(
    model: *const u8,
    len: usize,
    out: *mut CheckResult,
) -> u32 {
    // SAFETY: the caller's contract above.
    let result = check_model(unsafe { core::slice::from_raw_parts(model, len) });
    unsafe { out.write(result) };
    result.status
}

#[cfg(test)]
mod tests {
    use super::*;

    fn header_bytes(h: &ModelHeader) -> Vec<u8> {
        // SAFETY: ModelHeader is repr(C) plain data with no padding (layout tests).
        unsafe {
            core::slice::from_raw_parts(
                (h as *const ModelHeader).cast::<u8>(),
                size_of::<ModelHeader>(),
            )
        }
        .to_vec()
    }

    fn good() -> ModelHeader {
        ModelHeader {
            magic: MODEL_MAGIC,
            layout_version: LAYOUT_VERSION,
            component_count: 7,
            stage_count: 2,
            reference_length: 0.066,
            reference_area: 0.003_421_19,
            ..ModelHeader::default()
        }
    }

    #[test]
    fn reads_back_a_good_header() {
        let r = check_model(&header_bytes(&good()));
        assert_eq!(r.status, STATUS_OK);
        assert_eq!((r.component_count, r.stage_count), (7, 2));
        assert_eq!(r.reference_length.to_bits(), 0.066f64.to_bits());
        assert_eq!(r.reference_area.to_bits(), 0.003_421_19f64.to_bits());
    }

    #[test]
    fn refuses_a_short_buffer() {
        let bytes = header_bytes(&good());
        assert_eq!(
            check_model(&bytes[..bytes.len() - 1]).status,
            STATUS_TOO_SHORT
        );
        assert_eq!(check_model(&[]).status, STATUS_TOO_SHORT);
    }

    #[test]
    fn refuses_a_wrong_magic_or_version() {
        let bad_magic = ModelHeader { magic: 0, ..good() };
        assert_eq!(
            check_model(&header_bytes(&bad_magic)).status,
            STATUS_BAD_MAGIC
        );
        let bad_version = ModelHeader {
            layout_version: LAYOUT_VERSION + 1,
            ..good()
        };
        assert_eq!(
            check_model(&header_bytes(&bad_version)).status,
            STATUS_BAD_VERSION
        );
    }

    #[test]
    fn aero_forces_refuses_a_model_shorter_than_its_counts() {
        let h = ModelHeader {
            instance_count: 1,
            ..good()
        };
        assert_eq!(
            aero_forces(&header_bytes(&h), 0.3, 0.0, 0.0).status,
            STATUS_TOO_SHORT
        );
        assert_eq!(
            aero_forces(&header_bytes(&good()), 0.3, 0.0, 0.0).status,
            STATUS_OK
        );
        let bad = ModelHeader { magic: 0, ..good() };
        assert_eq!(
            aero_forces(&header_bytes(&bad), 0.3, 0.0, 0.0).status,
            STATUS_BAD_MAGIC
        );
    }

    #[test]
    fn motor_reads_refuse_a_model_without_its_structure_or_room_for_the_rows() {
        let bytes = header_bytes(&good());
        assert_eq!(motor_timeline(&bytes, &mut []), STATUS_OK);
        let mut out = vec![0u8; motor_eval_size(0, 0)];
        assert_eq!(
            motor_eval(&bytes, 0.0, 101325.0, &mut out),
            STATUS_BAD_INDEX
        );
        let counted = ModelHeader {
            motor_count: 1,
            ..good()
        };
        assert_eq!(
            motor_eval(&header_bytes(&counted), 0.0, 101325.0, &mut out),
            STATUS_TOO_SHORT
        );
    }

    #[test]
    fn a_flight_answers_a_refused_model_or_options_with_its_header_alone() {
        let status = |out: &[u8]| {
            assert_eq!(out.len(), size_of::<layout::FlightHeader>());
            // SAFETY: the answer is exactly one header.
            unsafe { core::ptr::read_unaligned(out.as_ptr().cast::<layout::FlightHeader>()) }.status
        };
        let bytes = header_bytes(&good());
        assert_eq!(status(&flight(&bytes, &[])), STATUS_BAD_INDEX);
        let bad = ModelHeader { magic: 0, ..good() };
        assert_eq!(status(&flight(&header_bytes(&bad), &[])), STATUS_BAD_MAGIC);
        assert!(matches!(
            sim::flight::Settings::read(&[0; 8]),
            Err(layout::STATUS_BAD_OPTIONS)
        ));
    }

    #[test]
    fn an_answer_carries_its_size_and_frees_by_it() {
        let bytes = header_bytes(&good());
        // SAFETY: the buffers address their lengths; the answer is freed once, after its last read.
        unsafe {
            let out = astra_flight(bytes.as_ptr(), bytes.len(), [].as_ptr(), 0);
            assert!(!out.is_null());
            assert_eq!(astra_answer_size(out), size_of::<layout::FlightHeader>());
            let header = core::ptr::read_unaligned(out.cast::<layout::FlightHeader>());
            assert_eq!(header.status, STATUS_BAD_INDEX);
            astra_free_answer(out);
            astra_free_answer(core::ptr::null_mut());
            assert!(astra_expression_replay(bytes.as_ptr(), 0, [].as_ptr(), 0, 0).is_null());
        }
    }

    #[test]
    fn a_size_no_allocation_can_have_is_a_null_pointer() {
        assert!(astra_alloc(usize::MAX).is_null());
        assert!(astra_alloc(isize::MAX as usize).is_null());
        // SAFETY: a null pointer, or a size astra_alloc refused, frees nothing.
        unsafe {
            astra_free(core::ptr::null_mut(), 8);
            astra_free(core::ptr::null_mut(), usize::MAX);
        }
    }

    #[test]
    fn exports_round_trip_through_kernel_memory() {
        let bytes = header_bytes(&good());
        let model = astra_alloc(bytes.len());
        let out = astra_alloc(size_of::<CheckResult>()).cast::<CheckResult>();
        // SAFETY: both buffers were just allocated at these sizes.
        unsafe {
            core::ptr::copy_nonoverlapping(bytes.as_ptr(), model, bytes.len());
            assert_eq!(astra_check_model(model, bytes.len(), out), STATUS_OK);
            assert_eq!((*out).component_count, 7);
            astra_free(out.cast::<u8>(), size_of::<CheckResult>());
            astra_free(model, bytes.len());
        }
    }
}
