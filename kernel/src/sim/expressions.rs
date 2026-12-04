//! Custom expressions calculated during the flight, as OpenRocket's CustomExpressionSimulationListener calculates them:
//! after every step (firePostStep), each expression in list order is evaluated against the branch as it stands then
//! and its value set into the branch's last point.
//!
//! | here                  | OpenRocket                                                                       |
//! | --------------------- | -------------------------------------------------------------------------------- |
//! | `Evaluator::post`     | CustomExpressionSimulationListener.postStep, CustomExpression.evaluateDouble     |
//! | `Evaluator::evaluate` | CustomExpression.evaluate (ExpressionCache.at, then each part, then calculate)   |
//! | `Evaluator::index`    | IndexExpression.evaluate                                                         |
//! | `Evaluator::range`    | RangeExpression.evaluate, ArrayUtils.range                                       |
//! | `Series`              | BranchSeries: a type's points against time, a time repeated keeping the later    |
//! | `Machine::run`        | exp4j's PostfixExpression.calculate over CalculationToken, Variable and Functions |
//!
//! What a step's evaluation sees is what the listener sees: the branch's last point as it stands (its time step as
//! the stepper left it so far), every earlier point as it now is, each built-in type only once the branch has stored
//! it (a type it lacks reads as unknown, as a fresh build's placeholder does), the earlier expressions' values just set
//! into this point, and a range sampled at the options' time step. Only the branch's last point ever changes after it
//! is stored, so a series holds each earlier point once it is final and the last point is laid over it for the read.
//!
//! The front end (engine-astra/ts/expressions/) parses each formula as exp4j does and writes its postfix order as ops
//! (layout `ExpressionOp`); a formula that does not compute with every variable unknown is never flown, so a program
//! here never runs out of operands. Every function goes through `libm`, never the host's math.
use super::environment::JavaRandom;
use crate::aero::math::{clamp, equals, jmax, jmin};
use crate::layout::{
    CUSTOM_BINF, CUSTOM_LCLIP, CUSTOM_MAX, CUSTOM_MEAN, CUSTOM_MIN, CUSTOM_RMS, CUSTOM_STDEV,
    CUSTOM_TNEAR, CUSTOM_TRAPZ, CUSTOM_UCLIP, CUSTOM_VAR, ExpressionEntry, ExpressionOp,
    ExpressionPart, ExpressionSet, FUNCTION_ABS, FUNCTION_ACOS, FUNCTION_ASIN, FUNCTION_ATAN,
    FUNCTION_CBRT, FUNCTION_CEIL, FUNCTION_COS, FUNCTION_COSH, FUNCTION_EXP, FUNCTION_EXPM1,
    FUNCTION_FLOOR, FUNCTION_LOG, FUNCTION_LOG10, FUNCTION_RANDOM, FUNCTION_ROUND, FUNCTION_SIN,
    FUNCTION_SINH, FUNCTION_SQRT, FUNCTION_TAN, FUNCTION_TANH, FlightRow, OP_ADD, OP_BUILTIN,
    OP_CUSTOM, OP_DIVIDE, OP_EXPRESSION, OP_FUNCTION, OP_MODULO, OP_MULTIPLY, OP_NEGATE, OP_NUMBER,
    OP_PART, OP_POWER, OP_SUBTRACT, OP_UNKNOWN, PART_INDEX, PART_RANGE, REDUCE_APOGEE,
    REDUCE_FINAL, REDUCE_MAX, REDUCE_MIN, ReplayPoint, STATUS_BAD_OPTIONS, STORED_ACCELERATION,
    STORED_CONDITIONS, STORED_CORIOLIS, STORED_DATA, STORED_FORCES, STORED_MASS, STORED_MOTOR_MASS,
    STORED_PAST_GUIDE, STORED_STABILITY,
};
use core::mem::size_of;

/// A type the branch never has: OpenRocket never stores the yaw damping moment coefficient.
const NEVER: u32 = u32::MAX;

/// Each built-in type in EXPRESSION_SYMBOLS' order: its column, and the STORED_* parts a branch must have stored for it
/// (0: the status stores it at every point).
type Builtin = (fn(&FlightRow) -> f64, u32);

const BUILTINS: [Builtin; 71] = [
    (|r| r.time, 0),
    (|r| r.altitude, 0),
    (|r| r.altitude_above_sea, 0),
    (|r| r.velocity_z, 0),
    (|r| r.acceleration_z, STORED_ACCELERATION),
    (|r| r.acceleration_body_z, STORED_ACCELERATION),
    (|r| r.velocity_total, 0),
    (|r| r.acceleration_total, STORED_ACCELERATION),
    (|r| r.position_x, 0),
    (|r| r.acceleration_x, STORED_ACCELERATION),
    (|r| r.acceleration_body_x, STORED_ACCELERATION),
    (|r| r.position_y, 0),
    (|r| r.acceleration_y, STORED_ACCELERATION),
    (|r| r.acceleration_body_y, STORED_ACCELERATION),
    (|r| r.position_xy, 0),
    (|r| r.position_direction, 0),
    (|r| r.velocity_xy, 0),
    (|r| r.acceleration_xy, STORED_ACCELERATION),
    (|r| r.latitude, 0),
    (|r| r.longitude, 0),
    (|r| r.gravity, STORED_DATA),
    (|r| r.aoa, STORED_CONDITIONS),
    (|r| r.roll_rate, STORED_CONDITIONS),
    (|r| r.pitch_rate, STORED_CONDITIONS),
    (|r| r.yaw_rate, STORED_CONDITIONS),
    (|r| r.mass, STORED_MASS),
    (|r| r.motor_mass, STORED_MOTOR_MASS),
    (|r| r.longitudinal_inertia, STORED_MASS),
    (|r| r.rotational_inertia, STORED_MASS),
    (|r| r.cp_location, STORED_PAST_GUIDE),
    (|r| r.cg_location, STORED_MASS),
    (|r| r.stability, STORED_STABILITY),
    (|r| r.mach_number, STORED_CONDITIONS),
    (|r| r.reynolds_number, STORED_CONDITIONS),
    (|r| r.thrust_force, STORED_DATA),
    (|r| r.thrust_weight_ratio, STORED_MASS),
    (|r| r.drag_force, STORED_DATA),
    (|r| r.drag_coeff, STORED_FORCES),
    (|r| r.axial_drag_coeff, STORED_FORCES),
    (|r| r.friction_drag_coeff, STORED_FORCES),
    (|r| r.pressure_drag_coeff, STORED_FORCES),
    (|r| r.base_drag_coeff, STORED_FORCES),
    (|r| r.normal_force_coeff, STORED_PAST_GUIDE),
    (|r| r.cna, STORED_PAST_GUIDE),
    (|r| r.pitch_moment_coeff, STORED_STABILITY),
    (|r| r.yaw_moment_coeff, STORED_STABILITY),
    (|r| r.side_force_coeff, STORED_PAST_GUIDE),
    (|r| r.roll_moment_coeff, STORED_PAST_GUIDE),
    (|r| r.roll_forcing_coeff, STORED_PAST_GUIDE),
    (|r| r.roll_damping_coeff, STORED_PAST_GUIDE),
    (|r| r.pitch_damping_moment_coeff, STORED_PAST_GUIDE),
    (|_| f64::NAN, NEVER),
    (|r| r.damping_moment_coeff, STORED_DATA),
    (|r| r.damping_moment_coeff_aerodynamic, STORED_DATA),
    (|r| r.damping_moment_coeff_propulsive, STORED_DATA),
    (|r| r.corrective_moment_coeff, STORED_DATA),
    (|r| r.damping_ratio, STORED_DATA),
    (|r| r.natural_frequency, STORED_DATA),
    (|r| r.coriolis_acceleration, STORED_CORIOLIS),
    (|r| r.reference_length, STORED_CONDITIONS),
    (|r| r.reference_area, STORED_CONDITIONS),
    (|r| r.orientation_theta, 0),
    (|r| r.orientation_phi, 0),
    (|r| r.wind_velocity, STORED_DATA),
    (|r| r.wind_direction, STORED_DATA),
    (|r| r.air_temperature, STORED_CONDITIONS),
    (|r| r.air_pressure, STORED_CONDITIONS),
    (|r| r.air_density, STORED_CONDITIONS),
    (|r| r.speed_of_sound, STORED_CONDITIONS),
    (|r| r.time_step, STORED_DATA),
    // astra's own clock (SimulationStatus.storeData's computation time), recorded at every point.
    (|r| r.computation_time, 0),
];

/// `tc`'s place in EXPRESSION_SYMBOLS.
const CLOCK: u32 = 70;

/// Each custom function's argument count, by CUSTOM_*.
const CUSTOM_ARGS: [usize; 11] = [1, 1, 1, 1, 1, 1, 2, 2, 3, 1, 2];

/// Function codes exp4j knows (FUNCTION_* run 0 to 19).
const FUNCTIONS: u32 = 20;

fn read_at<T: Copy>(bytes: &[u8], at: usize) -> Option<T> {
    if bytes.len() < at.checked_add(size_of::<T>())? {
        return None;
    }
    // SAFETY: the bounds were checked above; read_unaligned needs no alignment; T is repr(C) plain data.
    Some(unsafe { core::ptr::read_unaligned(bytes.as_ptr().add(at).cast::<T>()) })
}

fn read_rows<T: Copy>(bytes: &[u8], at: usize, count: u32) -> Option<Vec<T>> {
    (0..count as usize)
        .map(|i| read_at(bytes, at + i * size_of::<T>()))
        .collect()
}

/// Where a series' values come from: a built-in type, or an expression of the flight.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Source {
    Builtin(u32),
    Expression(u32),
    Never,
}

/// The flight's expressions as the front end compiled them.
#[derive(Clone, Debug)]
pub struct Program {
    entries: Vec<ExpressionEntry>,
    parts: Vec<ExpressionPart>,
    ops: Vec<ExpressionOp>,
    constants: Vec<f64>,
    /// Each distinct series the parts read, and each part's.
    sources: Vec<Source>,
    part_series: Vec<usize>,
    /// Whether any expression reads the computation time, the only reason a flight reads the host's clock.
    pub reads_clock: bool,
}

impl Program {
    /// The ExpressionSet at `at` and its rows; STATUS_BAD_OPTIONS for a short buffer or a program that would read
    /// outside its tables or run out of operands.
    pub fn read(bytes: &[u8], at: usize) -> Result<Self, u32> {
        let bad = STATUS_BAD_OPTIONS;
        let set: ExpressionSet = read_at(bytes, at).ok_or(bad)?;
        let mut at = at + size_of::<ExpressionSet>();
        let entries: Vec<ExpressionEntry> =
            read_rows(bytes, at, set.expression_count).ok_or(bad)?;
        at += entries.len() * size_of::<ExpressionEntry>();
        let parts: Vec<ExpressionPart> = read_rows(bytes, at, set.part_count).ok_or(bad)?;
        at += parts.len() * size_of::<ExpressionPart>();
        let ops: Vec<ExpressionOp> = read_rows(bytes, at, set.op_count).ok_or(bad)?;
        at += ops.len() * size_of::<ExpressionOp>();
        let constants: Vec<f64> = read_rows(bytes, at, set.constant_count).ok_or(bad)?;
        let count = entries.len() as u32;
        let source = |kind: u32, index: u32| match kind {
            OP_BUILTIN if (index as usize) < BUILTINS.len() => Some(Source::Builtin(index)),
            OP_EXPRESSION if index < count => Some(Source::Expression(index)),
            OP_UNKNOWN => Some(Source::Never),
            _ => None,
        };
        let mut sources = Vec::new();
        let mut part_series = Vec::with_capacity(parts.len());
        let mut reads_clock = false;
        for p in &parts {
            if p.kind != PART_INDEX && p.kind != PART_RANGE {
                return Err(bad);
            }
            let s = source(p.series_kind, p.series).ok_or(bad)?;
            reads_clock |= s == Source::Builtin(CLOCK);
            let slot = sources.iter().position(|&x| x == s).unwrap_or_else(|| {
                sources.push(s);
                sources.len() - 1
            });
            part_series.push(slot);
        }
        let program = Self {
            entries,
            parts,
            ops,
            constants,
            sources,
            part_series,
            reads_clock,
        };
        for e in &program.entries {
            let part_end = (e.part_offset as usize).checked_add(e.part_count as usize);
            if part_end.is_none_or(|end| end > program.parts.len()) {
                return Err(bad);
            }
            program.check(e.op_offset, e.op_count, e.part_count, count)?;
            for p in &program.parts[e.part_offset as usize..][..e.part_count as usize] {
                program.check(p.op_offset, p.op_count, 0, count)?;
                if p.kind == PART_RANGE {
                    program.check(p.end_offset, p.end_count, 0, count)?;
                }
            }
        }
        let mut program = program;
        program.reads_clock |= program
            .ops
            .iter()
            .any(|op| op.code == OP_BUILTIN && op.arg == CLOCK);
        Ok(program)
    }

    /// A run of ops that stays inside the tables and always has its operands, ending with a value on the stack.
    fn check(&self, offset: u32, count: u32, parts: u32, expressions: u32) -> Result<(), u32> {
        let bad = STATUS_BAD_OPTIONS;
        let ops = self.ops_at(offset, count).ok_or(bad)?;
        let mut depth = 0usize;
        for op in ops {
            let (pops, valid) = match op.code {
                OP_NUMBER => (0, (op.arg as usize) < self.constants.len()),
                OP_BUILTIN => (0, (op.arg as usize) < BUILTINS.len()),
                OP_EXPRESSION => (0, op.arg < expressions),
                OP_UNKNOWN => (0, true),
                OP_PART => (0, op.arg < parts),
                OP_FUNCTION => (1, op.arg < FUNCTIONS),
                OP_CUSTOM => (
                    CUSTOM_ARGS.get(op.arg as usize).copied().unwrap_or(0),
                    (op.arg as usize) < CUSTOM_ARGS.len(),
                ),
                OP_ADD | OP_SUBTRACT | OP_MULTIPLY | OP_DIVIDE | OP_MODULO | OP_POWER => (2, true),
                OP_NEGATE => (1, true),
                _ => (0, false),
            };
            if !valid || depth < pops {
                return Err(bad);
            }
            depth = depth - pops + 1;
        }
        if depth == 0 { Err(bad) } else { Ok(()) }
    }

    fn ops_at(&self, offset: u32, count: u32) -> Option<&[ExpressionOp]> {
        let start = offset as usize;
        self.ops.get(start..start.checked_add(count as usize)?)
    }

    fn ops_of(&self, offset: u32, count: u32) -> &[ExpressionOp] {
        // Checked when the program was read.
        self.ops_at(offset, count).unwrap_or(&[])
    }

    /// How many expressions the flight calculates.
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// Whether any expression has an index or range, which read the branch's earlier points.
    fn has_series(&self) -> bool {
        !self.sources.is_empty()
    }
}

/// A value on the calculation's stack: exp4j's Variable as a double, an array (a range's samples, or what a calculation
/// over them gives: no start or step), or the placeholder of an unknown one. An array's values are in the arena.
#[derive(Clone, Copy, Debug)]
enum V {
    D(f64),
    A {
        at: usize,
        len: usize,
        start: f64,
        step: f64,
    },
    U,
}

/// A type's points against time as BranchSeries keeps them: a time repeated keeps the later value.
#[derive(Clone, Debug, Default)]
struct Series {
    x: Vec<f64>,
    y: Vec<f64>,
}

impl Series {
    fn clear(&mut self) {
        self.x.clear();
        self.y.clear();
    }

    fn add(&mut self, t: f64, v: f64) {
        let n = self.x.len();
        if n > 0 && t == self.x[n - 1] {
            self.y[n - 1] = v;
        } else {
            // A branch's time never runs back: the flight fails such a step (FAIL_BACKWARDS).
            self.x.push(t);
            self.y.push(v);
        }
    }

    /// The branch's last point laid over the final ones: the earlier value it replaces, if its time repeats one.
    fn lay(&mut self, t: f64, v: f64) -> Option<f64> {
        let n = self.x.len();
        if n > 0 && t == self.x[n - 1] {
            Some(core::mem::replace(&mut self.y[n - 1], v))
        } else {
            self.x.push(t);
            self.y.push(v);
            None
        }
    }

    fn lift(&mut self, laid: Option<f64>) {
        match laid {
            Some(v) => {
                let n = self.y.len();
                self.y[n - 1] = v;
            }
            None => {
                self.x.pop();
                self.y.pop();
            }
        }
    }

    /// `at` is the first point not before t: that point's value at its own time, linear from the point before it
    /// otherwise, and the last value past them all.
    fn between(&self, at: usize, t: f64) -> f64 {
        let n = self.x.len();
        if at == n {
            return self.y[n - 1];
        }
        if at == 0 || self.x[at] == t {
            return self.y[at];
        }
        let x1 = self.x[at - 1];
        let y1 = self.y[at - 1];
        (t - x1) / (self.x[at] - x1) * (self.y[at] - y1) + y1
    }

    /// The first point at or after t; a NaN is after them all, as in the interpolator.
    fn value_at(&self, t: f64) -> f64 {
        let (mut lo, mut hi) = (0, self.x.len());
        while lo < hi {
            let mid = (lo + hi) >> 1;
            if self.x[mid] >= t {
                hi = mid;
            } else {
                lo = mid + 1;
            }
        }
        self.between(lo, t)
    }

    /// At ascending times, as ArrayUtils.range makes them.
    fn values_at(&self, times: &[f64], out: &mut Vec<f64>) {
        let mut at = 0;
        for &t in times {
            while at < self.x.len() && !(self.x[at] >= t) {
                at += 1;
            }
            out.push(self.between(at, t));
        }
    }
}

/// java.lang.Math.round, as a double: the nearest long, a half toward positive infinity, NaN 0, held to a long's range.
fn java_round(x: f64) -> f64 {
    const LONG: f64 = 9_223_372_036_854_775_808.0;
    if x.is_nan() {
        return 0.0;
    }
    if x >= LONG {
        return LONG;
    }
    if x <= -LONG {
        return -LONG;
    }
    let f = libm::floor(x);
    let r = if x - f >= 0.5 { f + 1.0 } else { f };
    if r == 0.0 { 0.0 } else { r }
}

/// ArrayUtils.mean: NaN values left out, NaN when none is left.
fn mean(v: &[f64]) -> f64 {
    let (mut sum, mut count) = (0.0, 0usize);
    for &x in v {
        if !x.is_nan() {
            sum += x;
            count += 1;
        }
    }
    if count == 0 {
        f64::NAN
    } else {
        sum / count as f64
    }
}

/// ArrayUtils.variance.
fn variance(v: &[f64]) -> f64 {
    let mu = mean(v);
    let (mut squares, mut count) = (0.0, 0usize);
    for &x in v {
        if !x.is_nan() {
            let d = mu - x;
            squares += d * d;
            count += 1;
        }
    }
    if count == 0 {
        f64::NAN
    } else {
        squares / count as f64
    }
}

/// ArrayUtils.min and max: java.lang.Math's along the array.
fn fold(v: &[f64], f: fn(f64, f64) -> f64) -> f64 {
    let mut m = v.first().copied().unwrap_or(f64::NAN);
    for &x in v.iter().skip(1) {
        m = f(m, x);
    }
    m
}

/// The calculation's stack and the arena its arrays live in, and `random`'s generator.
struct Machine {
    stack: Vec<V>,
    arena: Vec<f64>,
    random: JavaRandom,
}

impl Machine {
    fn pop(&mut self) -> V {
        // A program is checked to have its operands when it is read.
        self.stack.pop().unwrap_or(V::U)
    }

    /// Variable.getDoubleValue: an array's first value, NaN for an unknown one.
    fn double(&self, v: V) -> f64 {
        match v {
            V::D(x) => x,
            V::A { at, len, .. } => {
                if len > 0 {
                    self.arena[at]
                } else {
                    f64::NAN
                }
            }
            V::U => f64::NAN,
        }
    }

    /// Variable.getArrayValue: an array's values in the arena, or the one double in `one`.
    fn slice<'s>(&'s self, v: V, one: &'s mut [f64; 1]) -> &'s [f64] {
        match v {
            V::A { at, len, .. } => &self.arena[at..at + len],
            _ => {
                one[0] = self.double(v);
                &*one
            }
        }
    }

    fn operate(code: u32, a: f64, b: f64) -> f64 {
        match code {
            OP_ADD => a + b,
            OP_SUBTRACT => a - b,
            OP_MULTIPLY => a * b,
            OP_DIVIDE => a / b,
            OP_MODULO => a % b,
            OP_POWER => libm::pow(a, b),
            _ => -a,
        }
    }

    /// OperatorToken.applyOperation after CalculationToken.expandVariables: with any array among the operands, each
    /// double repeated and each array padded with zeros to the longest, an unknown making the whole unknown; with none,
    /// by the first operand's kind (an unknown second operand reads as NaN).
    fn apply_operator(&mut self, code: u32, left: V, right: Option<V>) -> V {
        let operands = [Some(left), right];
        let mut length = 0;
        for v in operands.iter().flatten() {
            if let V::A { len, .. } = *v {
                length = length.max(len);
            }
        }
        if length == 0 {
            return match left {
                V::U => V::U,
                _ => {
                    let a = self.double(left);
                    let b = right.map_or(f64::NAN, |r| self.double(r));
                    V::D(Self::operate(code, a, b))
                }
            };
        }
        if operands.iter().flatten().any(|v| matches!(v, V::U)) {
            return V::U;
        }
        let element = |m: &Self, v: V, i: usize| match v {
            V::D(x) => x,
            V::A { at, len, .. } => {
                if i < len {
                    m.arena[at + i]
                } else {
                    0.0
                }
            }
            V::U => f64::NAN,
        };
        let at = self.arena.len();
        for i in 0..length {
            let a = element(self, left, i);
            let b = right.map_or(f64::NAN, |r| element(self, r, i));
            self.arena.push(Self::operate(code, a, b));
        }
        V::A {
            at,
            len: length,
            start: f64::NAN,
            step: f64::NAN,
        }
    }

    /// FunctionToken.applyFunction, java.lang.Math's functions through libm.
    fn function(&mut self, f: u32, x: f64) -> f64 {
        match f {
            FUNCTION_ABS => x.abs(),
            FUNCTION_ACOS => libm::acos(x),
            FUNCTION_ASIN => libm::asin(x),
            FUNCTION_ATAN => libm::atan(x),
            FUNCTION_CBRT => libm::cbrt(x),
            FUNCTION_CEIL => libm::ceil(x),
            FUNCTION_COS => libm::cos(x),
            FUNCTION_COSH => libm::cosh(x),
            FUNCTION_EXP => libm::exp(x),
            FUNCTION_EXPM1 => libm::expm1(x),
            FUNCTION_FLOOR => libm::floor(x),
            FUNCTION_ROUND => java_round(x),
            FUNCTION_RANDOM => self.random.next_double() * x,
            FUNCTION_LOG => libm::log(x),
            FUNCTION_SIN => libm::sin(x),
            FUNCTION_SINH => libm::sinh(x),
            FUNCTION_SQRT => libm::sqrt(x),
            FUNCTION_TAN => libm::tan(x),
            FUNCTION_TANH => libm::tanh(x),
            FUNCTION_LOG10 => libm::log10(x),
            _ => f64::NAN,
        }
    }

    /// A function on a value: each of an array's values, nothing of an unknown one.
    fn apply_function(&mut self, f: u32, v: V) -> V {
        match v {
            V::D(x) => V::D(self.function(f, x)),
            V::A { at, len, .. } => {
                let out = self.arena.len();
                for i in 0..len {
                    let x = self.arena[at + i];
                    let y = self.function(f, x);
                    self.arena.push(y);
                }
                V::A {
                    at: out,
                    len,
                    start: f64::NAN,
                    step: f64::NAN,
                }
            }
            V::U => V::U,
        }
    }

    /// Functions' own, on their arguments in order.
    fn custom(&self, f: u32, args: &[V]) -> f64 {
        let a = args.first().copied().unwrap_or(V::U);
        let b = args.get(1).copied().unwrap_or(V::U);
        let c = args.get(2).copied().unwrap_or(V::U);
        let mut one = [0.0];
        match f {
            CUSTOM_MEAN => mean(self.slice(a, &mut one)),
            CUSTOM_MIN => fold(self.slice(a, &mut one), jmin),
            CUSTOM_MAX => fold(self.slice(a, &mut one), jmax),
            CUSTOM_VAR => variance(self.slice(a, &mut one)),
            CUSTOM_STDEV => libm::sqrt(variance(self.slice(a, &mut one))),
            CUSTOM_RMS => {
                let v = self.slice(a, &mut one);
                let m = mean(v);
                let s = libm::sqrt(variance(v));
                libm::sqrt(m * m + s * s)
            }
            CUSTOM_LCLIP => {
                let (val, clip) = (self.double(a), self.double(b));
                if val < clip { clip } else { val }
            }
            CUSTOM_UCLIP => {
                let (val, clip) = (self.double(a), self.double(b));
                if val > clip { clip } else { val }
            }
            CUSTOM_BINF => {
                let (min, max) = (self.double(b), self.double(c));
                let v = self.slice(a, &mut one);
                let inside = v.iter().filter(|&&x| x < max && x > min).count();
                inside as f64 / v.len() as f64
            }
            CUSTOM_TRAPZ => {
                // ArrayUtils.trapz over a range's samples, a step apart: a NaN pair counts nothing.
                let dt = match a {
                    V::A { step, .. } => step,
                    _ => f64::NAN,
                };
                let y = self.slice(a, &mut one);
                if y.len() <= 1 || dt <= 0.0 {
                    return 0.0;
                }
                let mut sum = 0.0;
                for i in 1..y.len() {
                    let pair = y[i] + y[i - 1];
                    if !pair.is_nan() {
                        sum += pair;
                    }
                }
                sum * 0.5 * dt
            }
            CUSTOM_TNEAR => {
                // ArrayUtils.tnear: the time of the first sample nearest the value.
                let (start, step) = match a {
                    V::A { start, step, .. } => (start, step),
                    _ => (f64::NAN, f64::NAN),
                };
                let near = self.double(b);
                let mut min = f64::INFINITY;
                let mut at = 0usize;
                for (i, &x) in self.slice(a, &mut one).iter().enumerate() {
                    let d = (x - near).abs();
                    if d < min {
                        min = d;
                        at = i;
                    }
                }
                start + at as f64 * step
            }
            _ => f64::NAN,
        }
    }

    /// PostfixExpression.calculate: the ops over the stack, each variable read by `read` (OP_BUILTIN, OP_EXPRESSION,
    /// OP_PART), the value left on top.
    fn run(&mut self, ops: &[ExpressionOp], constants: &[f64], read: &dyn Fn(u32, u32) -> V) -> V {
        self.stack.clear();
        for op in ops {
            let v = match op.code {
                OP_NUMBER => V::D(constants[op.arg as usize]),
                OP_BUILTIN | OP_EXPRESSION | OP_PART => read(op.code, op.arg),
                OP_UNKNOWN => V::U,
                OP_FUNCTION => {
                    let x = self.pop();
                    self.apply_function(op.arg, x)
                }
                OP_CUSTOM => {
                    let n = CUSTOM_ARGS[op.arg as usize];
                    let mut args = [V::U; 3];
                    for i in (0..n).rev() {
                        args[i] = self.pop();
                    }
                    V::D(self.custom(op.arg, &args[..n]))
                }
                OP_NEGATE => {
                    let x = self.pop();
                    self.apply_operator(OP_NEGATE, x, None)
                }
                code => {
                    let right = self.pop();
                    let left = self.pop();
                    self.apply_operator(code, left, Some(right))
                }
            };
            self.stack.push(v);
        }
        self.pop()
    }
}

/// The value of a type at a point: a built-in type's column, or an expression's value there.
fn value_of(s: Source, row: &FlightRow, values: &[f64]) -> f64 {
    match s {
        Source::Builtin(i) => (BUILTINS[i as usize].0)(row),
        Source::Expression(k) => values[k as usize],
        Source::Never => f64::NAN,
    }
}

/// The custom expressions of one flight, evaluated as the listener evaluates them.
pub struct Evaluator {
    program: Program,
    machine: Machine,
    /// Each distinct series the parts read, for the branch being flown.
    series: Vec<Series>,
    /// The parts' values for the expression being evaluated.
    part_values: Vec<V>,
    /// A range's sample times.
    times: Vec<f64>,
    /// s: the options' time step, a range's sample spacing.
    step: f64,
}

/// What the evaluation reads of the branch: its last point, its expression values there, the STORED_* parts it has
/// stored, and whether it had the expressions' types before this step.
pub struct Branch<'b> {
    pub last: &'b FlightRow,
    pub stored: u32,
    pub present: bool,
}

/// `random`'s seed, apart from the flight's own draws (Math.random in OpenRocket, which no seed reproduces).
const RANDOM_SEED: i64 = 0x0E78_7E55_1015;

impl Evaluator {
    pub fn new(program: Program, step: f64, seed: i32) -> Self {
        let most_parts = program
            .entries
            .iter()
            .map(|e| e.part_count as usize)
            .max()
            .unwrap_or(0);
        Self {
            series: vec![Series::default(); program.sources.len()],
            part_values: vec![V::U; most_parts],
            program,
            machine: Machine {
                stack: Vec::with_capacity(16),
                arena: Vec::new(),
                random: JavaRandom::new(i64::from(seed) ^ RANDOM_SEED),
            },
            times: Vec::new(),
            step,
        }
    }

    pub fn count(&self) -> usize {
        self.program.count()
    }

    /// Whether an expression reads the computation time, the only reason a flight reads the host's clock.
    pub fn reads_clock(&self) -> bool {
        self.program.reads_clock
    }

    /// Whether the series need the branch's points as they become final.
    pub fn keeps_series(&self) -> bool {
        self.program.has_series()
    }

    /// A new branch: its series start over (BranchSeries reads a branch it has not read from its first point).
    pub fn restart(&mut self) {
        for s in &mut self.series {
            s.clear();
        }
    }

    /// A point of the branch that is final: the next has been stored. `values` are its expression values.
    pub fn feed(&mut self, row: &FlightRow, values: &[f64]) {
        for (s, &source) in self.series.iter_mut().zip(&self.program.sources) {
            s.add(row.time, value_of(source, row, values));
        }
    }

    /// Whether the branch has a type: a built-in one once it has stored it, an expression once the listener has set
    /// it in the branch (this step, for an earlier one in the list).
    fn has(source: Source, b: &Branch, k: usize) -> bool {
        match source {
            Source::Builtin(i) => {
                let bits = BUILTINS[i as usize].1;
                bits != NEVER && b.stored & bits == bits
            }
            Source::Expression(j) => (j as usize) < k || b.present,
            Source::Never => false,
        }
    }

    /// CustomExpressionSimulationListener.postStep: each expression in turn into the last point's `values`.
    pub fn post(&mut self, b: &Branch, values: &mut [f64]) {
        for k in 0..self.program.count() {
            values[k] = self.evaluate(k, b, values);
        }
    }

    /// CustomExpression.evaluateDouble: NaN where it does not calculate, and for an infinity.
    fn evaluate(&mut self, k: usize, b: &Branch, values: &[f64]) -> f64 {
        self.machine.arena.clear();
        let entry = self.program.entries[k];
        for p in 0..entry.part_count as usize {
            let part_index = entry.part_offset as usize + p;
            self.part_values[p] = if self.program.parts[part_index].kind == PART_INDEX {
                self.index(part_index, k, b, values)
            } else {
                self.range(part_index, k, b, values)
            };
        }
        let parts = &self.part_values[..entry.part_count as usize];
        let read = |code: u32, arg: u32| -> V {
            match code {
                OP_PART => parts[arg as usize],
                _ => Self::variable(code, arg, k, b, values),
            }
        };
        let ops = self.program.ops_of(entry.op_offset, entry.op_count);
        let v = self.machine.run(ops, &self.program.constants, &read);
        let result = self.machine.double(v);
        if result.is_infinite() {
            f64::NAN
        } else {
            result
        }
    }

    /// ExpressionCache.at: a type's latest value, or unknown while the branch lacks it.
    fn variable(code: u32, arg: u32, k: usize, b: &Branch, values: &[f64]) -> V {
        let source = match code {
            OP_BUILTIN => Source::Builtin(arg),
            OP_EXPRESSION => Source::Expression(arg),
            _ => Source::Never,
        };
        if Self::has(source, b, k) {
            V::D(value_of(source, b.last, values))
        } else {
            V::U
        }
    }

    /// One formula of a part (an index, or a range's bound): its value as a double. A part inside it is never set.
    fn bound(&mut self, offset: u32, count: u32, k: usize, b: &Branch, values: &[f64]) -> f64 {
        let read = |code: u32, arg: u32| -> V {
            match code {
                OP_PART => V::U,
                _ => Self::variable(code, arg, k, b, values),
            }
        };
        let ops = self.program.ops_of(offset, count);
        let v = self.machine.run(ops, &self.program.constants, &read);
        self.machine.double(v)
    }

    /// IndexExpression.evaluate: the series at the time its formula gives, unknown while the branch lacks the type.
    fn index(&mut self, p: usize, k: usize, b: &Branch, values: &[f64]) -> V {
        let part = self.program.parts[p];
        let slot = self.program.part_series[p];
        let source = self.program.sources[slot];
        if !Self::has(source, b, k) {
            return V::U;
        }
        let t = self.bound(part.op_offset, part.op_count, k, b, values);
        let series = &mut self.series[slot];
        let laid = series.lay(b.last.time, value_of(source, b.last, values));
        let v = series.value_at(t);
        series.lift(laid);
        V::D(v)
    }

    /// RangeExpression.evaluate: the series' samples a time step apart from its start (at least 0) to its end (at most
    /// the branch's last time); unknown while the branch lacks the type, for a range that runs backward, and for one
    /// with no samples.
    fn range(&mut self, p: usize, k: usize, b: &Branch, values: &[f64]) -> V {
        let part = self.program.parts[p];
        let slot = self.program.part_series[p];
        let source = self.program.sources[slot];
        if !Self::has(source, b, k) {
            return V::U;
        }
        let start = clamp(
            self.bound(part.op_offset, part.op_count, k, b, values),
            0.0,
            f64::MAX,
        );
        let end = clamp(
            self.bound(part.end_offset, part.end_count, k, b, values),
            0.0,
            b.last.time,
        );
        if start > end {
            return V::U;
        }
        // ArrayUtils.range.
        let step = self.step;
        self.times.clear();
        if step > 0.0 && !start.is_nan() && !end.is_nan() {
            let count = libm::floor((end - start) / step) + 1.0;
            if count > 0.0 {
                // (int) count.
                let size = if count >= 2_147_483_647.0 {
                    2_147_483_647
                } else {
                    count as usize
                };
                let mut x = start;
                for _ in 0..size {
                    self.times.push(x);
                    x += step;
                }
            }
        }
        if self.times.is_empty() {
            return V::U;
        }
        let series = &mut self.series[slot];
        let laid = series.lay(b.last.time, value_of(source, b.last, values));
        let at = self.machine.arena.len();
        series.values_at(&self.times, &mut self.machine.arena);
        series.lift(laid);
        V::A {
            at,
            len: self.times.len(),
            start,
            step,
        }
    }
}

/// A recorded branch replayed through the expressions, for comparing this evaluator with OpenRocket's on OpenRocket's
/// own data: each point stored in turn, the earlier ones as recorded, and where the listener ran, the expressions
/// evaluated with the point's time step as it stood then. The values, `count` per point (NaN where the listener never
/// ran), and whether it ran at all (the branch then has the expressions' types).
pub fn replay(
    program: Program,
    step: f64,
    seed: i32,
    rows: &[FlightRow],
    points: &[ReplayPoint],
) -> (Vec<f64>, bool) {
    let mut e = Evaluator::new(program, step, seed);
    let n = e.count();
    let mut values = vec![f64::NAN; rows.len() * n];
    let (mut stored, mut present) = (0, false);
    for (i, (r, p)) in rows.iter().zip(points).enumerate() {
        if i > 0 {
            e.feed(&rows[i - 1], &values[(i - 1) * n..i * n]);
        }
        stored |= p.stored;
        if p.posted == 0 {
            continue;
        }
        let mut last = *r;
        last.time_step = p.time_step;
        let b = Branch {
            last: &last,
            stored,
            present,
        };
        e.post(&b, &mut values[i * n..(i + 1) * n]);
        present = true;
    }
    (values, present)
}

/// A batch's figures for its expressions, each reduced over the first branch's points as they become final: the
/// largest and smallest finite value, the last finite one, and the value at the apogee FlightData reads (the first
/// point whose altitude equals the highest within MathUtil.EPSILON). The apogee's candidates are kept as
/// sim/summary.rs keeps them, a point higher than every one before it while still within EPSILON of the highest, in a
/// window as small; a flight that would need more is flown again in full, as its summary is.
pub struct Reducer {
    kinds: Vec<u32>,
    figures: Vec<f64>,
    max_altitude: f64,
    /// Candidates: altitude, then each expression's value, `stride` apart.
    peaks: Vec<f64>,
    peak_first: usize,
    peak_end: usize,
    exact: bool,
}

/// sim/summary.rs's PEAKS.
const PEAKS: usize = 16;

/// The candidates the window holds.
#[cfg(not(test))]
const fn peaks() -> usize {
    PEAKS
}

#[cfg(test)]
thread_local! {
    /// A test's window, smaller than PEAKS so a real flight outgrows it and is flown again in full.
    pub static TEST_PEAKS: core::cell::Cell<usize> = const { core::cell::Cell::new(PEAKS) };
}

#[cfg(test)]
fn peaks() -> usize {
    TEST_PEAKS.with(core::cell::Cell::get)
}

impl Reducer {
    pub fn new(kinds: &[u32]) -> Self {
        let n = kinds.len();
        Self {
            kinds: kinds.to_vec(),
            figures: vec![f64::NAN; n],
            max_altitude: f64::NAN,
            peaks: vec![0.0; peaks() * (n + 1)],
            peak_first: 0,
            peak_end: 0,
            exact: true,
        }
    }

    fn stride(&self) -> usize {
        self.kinds.len() + 1
    }

    /// The next point of the first branch, once final, with its expression values.
    pub fn point(&mut self, row: &FlightRow, values: &[f64]) {
        for (k, &v) in values.iter().enumerate() {
            fold_figure(self.kinds[k], &mut self.figures[k], v);
        }
        let altitude = row.altitude;
        if self.max_altitude.is_nan() || altitude > self.max_altitude {
            self.max_altitude = altitude;
        }
        if altitude.is_nan() {
            self.exact = false;
            return;
        }
        let stride = self.stride();
        if self.peak_first < self.peak_end && !(altitude > self.peaks[(self.peak_end - 1) * stride])
        {
            return;
        }
        let cap = self.peaks.len() / stride;
        if self.peak_end == cap {
            self.peaks
                .copy_within(self.peak_first * stride..self.peak_end * stride, 0);
            self.peak_end -= self.peak_first;
            self.peak_first = 0;
            if self.peak_end == cap {
                self.exact = false;
                return;
            }
        }
        let at = self.peak_end * stride;
        self.peaks[at] = altitude;
        self.peaks[at + 1..at + stride].copy_from_slice(values);
        self.peak_end += 1;
        while !equals(self.peaks[self.peak_first * stride], self.max_altitude) {
            self.peak_first += 1;
        }
    }

    /// The figures, or None when the apogee needed a point the window dropped.
    pub fn finish(&self) -> Option<Vec<f64>> {
        if !self.exact {
            return None;
        }
        let stride = self.stride();
        let apogee = (self.peak_first < self.peak_end
            && equals(self.peaks[self.peak_first * stride], self.max_altitude))
        .then_some(self.peak_first * stride + 1);
        Some(
            self.kinds
                .iter()
                .enumerate()
                .map(|(k, &kind)| match (kind, apogee) {
                    (REDUCE_APOGEE, Some(at)) => finite(self.peaks[at + k]),
                    (REDUCE_APOGEE, None) => f64::NAN,
                    _ => self.figures[k],
                })
                .collect(),
        )
    }
}

fn finite(v: f64) -> f64 {
    if v.is_finite() { v } else { f64::NAN }
}

/// One value into a running figure: the largest, the smallest or the last finite value.
fn fold_figure(kind: u32, figure: &mut f64, v: f64) {
    if !v.is_finite() {
        return;
    }
    let take = match kind {
        REDUCE_MAX => figure.is_nan() || v > *figure,
        REDUCE_MIN => figure.is_nan() || v < *figure,
        REDUCE_FINAL => true,
        _ => false,
    };
    if take {
        *figure = v;
    }
}

/// The figures over a branch's recorded points and their expression values, `n` per point: what `Reducer` streams.
pub fn reduce(kinds: &[u32], rows: &[FlightRow], values: &[f64]) -> Vec<f64> {
    let n = kinds.len();
    let mut figures = vec![f64::NAN; n];
    let mut max_altitude = f64::NAN;
    for (i, r) in rows.iter().enumerate() {
        for k in 0..n {
            fold_figure(kinds[k], &mut figures[k], values[i * n + k]);
        }
        if max_altitude.is_nan() || r.altitude > max_altitude {
            max_altitude = r.altitude;
        }
    }
    let apogee = rows.iter().position(|r| equals(r.altitude, max_altitude));
    for (k, &kind) in kinds.iter().enumerate() {
        if kind == REDUCE_APOGEE {
            figures[k] = apogee.map_or(f64::NAN, |i| finite(values[i * n + k]));
        }
    }
    figures
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::EXPRESSION_SYMBOLS;

    fn op(code: u32, arg: u32) -> ExpressionOp {
        ExpressionOp { code, arg }
    }

    /// A machine and a calculation over ops with `h` = 10, `t` = 2, `r` (a part) an array [1, 2, 3, 4] from 1 a half
    /// apart, `u` (expression 0) unknown.
    fn calc(ops: &[ExpressionOp], constants: &[f64]) -> f64 {
        let mut m = Machine {
            stack: Vec::new(),
            arena: vec![1.0, 2.0, 3.0, 4.0],
            random: JavaRandom::new(1),
        };
        let read = |code: u32, arg: u32| match (code, arg) {
            (OP_BUILTIN, 1) => V::D(10.0),
            (OP_BUILTIN, 0) => V::D(2.0),
            (OP_PART, 0) => V::A {
                at: 0,
                len: 4,
                start: 1.0,
                step: 0.5,
            },
            _ => V::U,
        };
        let v = m.run(ops, constants, &read);
        m.double(v)
    }

    const H: ExpressionOp = ExpressionOp {
        code: OP_BUILTIN,
        arg: 1,
    };
    const R: ExpressionOp = ExpressionOp {
        code: OP_PART,
        arg: 0,
    };
    const U: ExpressionOp = ExpressionOp {
        code: OP_EXPRESSION,
        arg: 0,
    };

    fn c(i: u32) -> ExpressionOp {
        op(OP_NUMBER, i)
    }

    fn custom(f: u32) -> ExpressionOp {
        op(OP_CUSTOM, f)
    }

    #[test]
    fn the_symbol_table_is_the_layout_s() {
        assert_eq!(BUILTINS.len(), EXPRESSION_SYMBOLS.len());
        assert_eq!(EXPRESSION_SYMBOLS[CLOCK as usize], "tc");
        assert_eq!(EXPRESSION_SYMBOLS[51], "CζΨ");
        assert_eq!(BUILTINS[51].1, NEVER);
    }

    #[test]
    fn operators_and_functions_calculate_as_exp4j() {
        // 2^3^2, then -2^2 in the front end's postfix order, the sign first: (-2)^2.
        assert_eq!(
            calc(
                &[c(0), c(1), c(0), op(OP_POWER, 0), op(OP_POWER, 0)],
                &[2.0, 3.0]
            ),
            512.0
        );
        assert_eq!(
            calc(&[c(0), op(OP_NEGATE, 0), c(0), op(OP_POWER, 0)], &[2.0]),
            4.0
        );
        assert_eq!(calc(&[c(0), c(1), op(OP_MODULO, 0)], &[7.0, 3.0]), 1.0);
        assert_eq!(calc(&[c(0), c(1), op(OP_MODULO, 0)], &[-7.0, 3.0]), -1.0);
        // round(2.5) + round(-2.5) = 3 + -2; round(-0.4) is +0; a NaN rounds to 0.
        assert_eq!(java_round(2.5) + java_round(-2.5), 1.0);
        assert!(java_round(-0.4).is_sign_positive());
        assert_eq!(java_round(f64::NAN), 0.0);
        assert_eq!(java_round(0.499_999_999_999_999_94), 0.0);
        assert_eq!(java_round(1e300), 9_223_372_036_854_775_808.0);
        assert_eq!(
            calc(&[H, op(OP_NEGATE, 0), op(OP_FUNCTION, FUNCTION_ABS)], &[]),
            10.0
        );
    }

    #[test]
    fn custom_functions_read_their_arguments_in_order() {
        // lclip(h,5)+1 is lclip(h, 6) in the postfix order the front end writes.
        assert_eq!(
            calc(
                &[H, c(0), c(1), op(OP_ADD, 0), custom(CUSTOM_LCLIP)],
                &[5.0, 1.0]
            ),
            10.0
        );
        assert_eq!(
            calc(
                &[c(1), c(0), custom(CUSTOM_LCLIP), c(1), op(OP_ADD, 0)],
                &[5.0, 1.0]
            ),
            6.0
        );
        assert_eq!(calc(&[H, c(0), custom(CUSTOM_UCLIP)], &[5.0]), 5.0);
        assert_eq!(calc(&[R, custom(CUSTOM_MEAN)], &[]), 2.5);
        assert_eq!(
            calc(
                &[
                    R,
                    custom(CUSTOM_MAX),
                    R,
                    custom(CUSTOM_MIN),
                    op(OP_SUBTRACT, 0)
                ],
                &[]
            ),
            3.0
        );
        assert_eq!(calc(&[R, custom(CUSTOM_VAR)], &[]), 1.25);
        assert_eq!(calc(&[R, custom(CUSTOM_TRAPZ)], &[]), 3.75);
        assert_eq!(calc(&[R, c(0), custom(CUSTOM_TNEAR)], &[3.2]), 2.0);
        assert_eq!(
            calc(&[R, c(0), c(1), custom(CUSTOM_BINF)], &[1.0, 4.0]),
            0.5
        );
        // mean(1,2): mean takes one argument, the 2, and the 1 is left below it.
        assert_eq!(calc(&[c(0), c(1), custom(CUSTOM_MEAN)], &[1.0, 2.0]), 2.0);
    }

    #[test]
    fn arrays_expand_and_unknowns_spread_as_exp4j_s_variables() {
        // r*2 is [2, 4, 6, 8], read as its first; r+h is [11, ...].
        assert_eq!(calc(&[R, c(0), op(OP_MULTIPLY, 0)], &[2.0]), 2.0);
        assert_eq!(calc(&[R, H, op(OP_ADD, 0)], &[]), 11.0);
        // u+1 and 1+u: unknown, and NaN by the first operand.
        assert!(calc(&[U, c(0), op(OP_ADD, 0)], &[1.0]).is_nan());
        assert!(calc(&[c(0), U, op(OP_ADD, 0)], &[1.0]).is_nan());
        assert!(calc(&[U, custom(CUSTOM_MEAN)], &[]).is_nan());
        assert_eq!(calc(&[U, custom(CUSTOM_TRAPZ)], &[]), 0.0);
        // An array with an unknown is unknown; a function of an unknown is unknown, and round of it NaN, not 0.
        assert!(calc(&[R, U, op(OP_ADD, 0)], &[]).is_nan());
        assert!(calc(&[U, op(OP_FUNCTION, FUNCTION_ROUND)], &[]).is_nan());
        // trapz of a calculated array has no step.
        assert!(calc(&[R, c(0), op(OP_MULTIPLY, 0), custom(CUSTOM_TRAPZ)], &[2.0]).is_nan());
    }

    #[test]
    fn a_series_keeps_the_later_value_of_a_repeated_time_and_interpolates() {
        let mut s = Series::default();
        s.add(0.0, 0.0);
        s.add(1.0, 10.0);
        s.add(1.0, 20.0);
        s.add(2.0, 40.0);
        assert_eq!(s.value_at(0.5), 10.0);
        assert_eq!(s.value_at(1.0), 20.0);
        assert_eq!(s.value_at(1.5), 30.0);
        assert_eq!(s.value_at(9.0), 40.0);
        assert_eq!(s.value_at(f64::NAN), 40.0);
        assert_eq!(s.value_at(-1.0), 0.0);
        let laid = s.lay(2.0, 50.0);
        assert_eq!(s.value_at(2.0), 50.0);
        s.lift(laid);
        assert_eq!(s.value_at(2.0), 40.0);
        let laid = s.lay(3.0, 60.0);
        assert_eq!(s.value_at(2.5), 50.0);
        s.lift(laid);
        assert_eq!(s.x.len(), 3);
        let mut out = Vec::new();
        s.values_at(&[0.0, 0.5, 1.5, 5.0], &mut out);
        assert_eq!(out, vec![0.0, 10.0, 30.0, 40.0]);
    }

    #[test]
    fn a_program_that_runs_out_of_operands_is_refused() {
        let set = |ops: &[ExpressionOp]| {
            let mut bytes = Vec::new();
            let head = ExpressionSet {
                expression_count: 1,
                part_count: 0,
                op_count: ops.len() as u32,
                constant_count: 1,
            };
            let entry = ExpressionEntry {
                op_offset: 0,
                op_count: ops.len() as u32,
                part_offset: 0,
                part_count: 0,
            };
            // SAFETY: plain repr(C) data, read back as bytes.
            unsafe {
                bytes.extend_from_slice(core::slice::from_raw_parts(
                    (&raw const head).cast::<u8>(),
                    size_of::<ExpressionSet>(),
                ));
                bytes.extend_from_slice(core::slice::from_raw_parts(
                    (&raw const entry).cast::<u8>(),
                    size_of::<ExpressionEntry>(),
                ));
                for o in ops {
                    bytes.extend_from_slice(core::slice::from_raw_parts(
                        (o as *const ExpressionOp).cast::<u8>(),
                        size_of::<ExpressionOp>(),
                    ));
                }
            }
            bytes.extend_from_slice(&1.0f64.to_le_bytes());
            Program::read(&bytes, 0)
        };
        assert!(set(&[c(0), c(0), op(OP_ADD, 0)]).is_ok());
        assert_eq!(set(&[c(0), op(OP_ADD, 0)]).err(), Some(STATUS_BAD_OPTIONS));
        assert_eq!(set(&[]).err(), Some(STATUS_BAD_OPTIONS));
        assert_eq!(set(&[c(1)]).err(), Some(STATUS_BAD_OPTIONS));
        assert_eq!(set(&[op(OP_PART, 0)]).err(), Some(STATUS_BAD_OPTIONS));
        assert_eq!(
            set(&[op(OP_BUILTIN, CLOCK)]).map(|p| p.reads_clock),
            Ok(true)
        );
    }

    #[test]
    fn the_streamed_figures_are_the_recorded_ones() {
        let kinds = [REDUCE_MAX, REDUCE_MIN, REDUCE_FINAL, REDUCE_APOGEE];
        let mut random = JavaRandom::new(3);
        for case in 0..200 {
            let n = 1 + (random.next_double() * 80.0) as usize;
            let mut rows = Vec::new();
            let mut values = Vec::new();
            for i in 0..n {
                let mut r = FlightRow::nan();
                r.time = i as f64;
                r.altitude = if case % 3 == 0 && i > n / 2 {
                    500.0
                } else {
                    (i * (n - i)) as f64
                };
                rows.push(r);
                for _ in 0..kinds.len() {
                    let v = random.next_double();
                    values.push(if v < 0.1 { f64::NAN } else { v * 100.0 - 50.0 });
                }
            }
            let mut s = Reducer::new(&kinds);
            for (i, r) in rows.iter().enumerate() {
                s.point(r, &values[i * kinds.len()..(i + 1) * kinds.len()]);
            }
            let want = reduce(&kinds, &rows, &values);
            if let Some(have) = s.finish() {
                let same = have
                    .iter()
                    .zip(&want)
                    .all(|(a, b)| a.to_bits() == b.to_bits());
                assert!(same, "case {case}: streamed {have:?}, recorded {want:?}");
            }
        }
    }

    /// Points at these altitudes, each with expression values of its own, streamed into a Reducer of every kind.
    fn streamed(altitudes: &[f64]) -> (Reducer, Vec<FlightRow>, Vec<f64>) {
        let kinds = [REDUCE_MAX, REDUCE_MIN, REDUCE_FINAL, REDUCE_APOGEE];
        let mut s = Reducer::new(&kinds);
        let mut rows = Vec::new();
        let mut values = Vec::new();
        for (i, &altitude) in altitudes.iter().enumerate() {
            let mut r = FlightRow::nan();
            r.time = i as f64;
            r.altitude = altitude;
            let v: Vec<f64> = (0..kinds.len()).map(|k| (i * 7 + k) as f64).collect();
            s.point(&r, &v);
            rows.push(r);
            values.extend_from_slice(&v);
        }
        (s, rows, values)
    }

    #[test]
    fn a_window_of_rising_points_all_within_epsilon_of_the_highest_gives_up_at_the_seventeenth() {
        // Each 1e-7 m above the last: 1.6e-6 m apart in all, inside EPSILON's 1e-5 m at 1000 m.
        let altitudes: Vec<f64> = (0..17).map(|i| 1000.0 + f64::from(i) * 1e-7).collect();
        assert!(equals(altitudes[0], altitudes[16]));
        let (s, rows, values) = streamed(&altitudes[..16]);
        let kinds = s.kinds.clone();
        let have = s.finish().expect("sixteen candidates fit the window");
        let want = reduce(&kinds, &rows, &values);
        assert_eq!(
            have.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            want.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
        );
        // The apogee is the first point, the first within EPSILON of the highest.
        assert_eq!(want[3], 3.0);
        let (s, _, _) = streamed(&altitudes);
        assert!(
            s.finish().is_none(),
            "a seventeenth candidate overflows the window"
        );
    }

    #[test]
    fn a_nan_altitude_leaves_the_figures_to_the_recorded_points() {
        let (s, rows, values) = streamed(&[0.0, 10.0, f64::NAN, 20.0, 5.0]);
        assert!(s.finish().is_none());
        // What the flight flown again reduces: the highest is read past the NaN, as FlightData does.
        let want = reduce(&s.kinds, &rows, &values);
        assert_eq!(want, [28.0, 1.0, 30.0, 24.0]);
    }
}
