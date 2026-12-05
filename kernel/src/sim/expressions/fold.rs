//! What the evaluator does with each range, decided once from the program's ops, and the folds that let a whole-flight
//! range carry its figure from one step to the next.
//!
//! A range `x[a:b]` is sampled a time step apart from its start, by repeated addition from that start, so while the
//! start stays the same each sample's time stays the same from step to step. A sample reads only the series' points
//! around its time; the branch's points before its last final one never change again (only the last can take a later
//! value, from a point stored at the same time), so a sample no later than the point before the last final one is
//! the same at every later step. Those samples are folded once and kept: the figure each step is the kept fold carried
//! on over the samples after them, in the same order, so it is the figure the whole array gives to the bit.
//!
//! A range is folded when its samples go only through pure elementwise steps (a function other than `random`, a
//! negation, an operator with a constant) into the array argument of `mean`, `min`, `max` or `trapz`, of `binf` with
//! constant bounds, or of `tnear` with a constant value. A range whose array is read only as a double (its first value,
//! Variable.getDoubleValue), through elementwise steps with any doubles, is sampled at its start alone. Every other
//! range (`var`, `stdev` and `rms`, a bound or value that varies, an operand that varies under a fold, two ranges
//! combined, `random` over the samples) is sampled in full each step as before.
use super::machine::CUSTOM_ARGS;
use super::program::Program;
use crate::aero::math::{jmax, jmin};
use crate::layout::{
    CUSTOM_BINF, CUSTOM_LCLIP, CUSTOM_MAX, CUSTOM_MEAN, CUSTOM_MIN, CUSTOM_TNEAR, CUSTOM_TRAPZ,
    CUSTOM_UCLIP, ExpressionOp, FUNCTION_RANDOM, OP_ADD, OP_CUSTOM, OP_DIVIDE, OP_FUNCTION,
    OP_MODULO, OP_MULTIPLY, OP_NEGATE, OP_NUMBER, OP_PART, OP_POWER, OP_SUBTRACT, PART_RANGE,
};

#[cfg(test)]
thread_local! {
    /// A test's evaluator that samples every range in full, as before any range was folded.
    pub(crate) static TEST_UNPLANNED: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
}

/// ArrayUtils' mean, min, max, binf, trapz and tnear over an array's values in order, one value at a time.
#[derive(Clone, Copy, Debug)]
pub(super) struct Fold {
    kind: Kind,
    /// The values taken in.
    len: usize,
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    /// NaN values left out.
    Mean {
        sum: f64,
        count: usize,
    },
    /// java.lang.Math's min or max along the values.
    Extreme {
        max: bool,
        m: f64,
    },
    /// The pairs' sums, a NaN pair counting nothing, and the value before.
    Trapz {
        sum: f64,
        prev: f64,
    },
    Binf {
        min: f64,
        max: f64,
        inside: usize,
    },
    /// The first value nearest `near`.
    Tnear {
        near: f64,
        min: f64,
        at: usize,
    },
    None,
}

impl Fold {
    /// CUSTOM_* with its constant arguments after the array (binf's bounds, tnear's value).
    pub(super) fn new(custom: u32, args: [f64; 2]) -> Self {
        let kind = match custom {
            CUSTOM_MEAN => Kind::Mean { sum: 0.0, count: 0 },
            CUSTOM_MIN | CUSTOM_MAX => Kind::Extreme {
                max: custom == CUSTOM_MAX,
                m: f64::NAN,
            },
            CUSTOM_TRAPZ => Kind::Trapz {
                sum: 0.0,
                prev: f64::NAN,
            },
            CUSTOM_BINF => Kind::Binf {
                min: args[0],
                max: args[1],
                inside: 0,
            },
            CUSTOM_TNEAR => Kind::Tnear {
                near: args[0],
                min: f64::INFINITY,
                at: 0,
            },
            _ => Kind::None,
        };
        Self { kind, len: 0 }
    }

    pub(super) fn add(&mut self, x: f64) {
        match &mut self.kind {
            Kind::Mean { sum, count } => {
                if !x.is_nan() {
                    *sum += x;
                    *count += 1;
                }
            }
            Kind::Extreme { max, m } => {
                *m = if self.len == 0 {
                    x
                } else if *max {
                    jmax(*m, x)
                } else {
                    jmin(*m, x)
                };
            }
            Kind::Trapz { sum, prev } => {
                if self.len > 0 {
                    let pair = x + *prev;
                    if !pair.is_nan() {
                        *sum += pair;
                    }
                }
                *prev = x;
            }
            Kind::Binf { min, max, inside } => {
                if x < *max && x > *min {
                    *inside += 1;
                }
            }
            Kind::Tnear { near, min, at } => {
                let d = (x - *near).abs();
                if d < *min {
                    *min = d;
                    *at = self.len;
                }
            }
            Kind::None => {}
        }
        self.len += 1;
    }

    /// The figure: `start` and `step` are the array's (NaN for one a calculation gave), which trapz and tnear read.
    pub(super) fn finish(&self, start: f64, step: f64) -> f64 {
        match self.kind {
            Kind::Mean { sum, count } => {
                if count == 0 {
                    f64::NAN
                } else {
                    sum / count as f64
                }
            }
            Kind::Extreme { m, .. } => {
                if self.len == 0 {
                    f64::NAN
                } else {
                    m
                }
            }
            Kind::Trapz { sum, .. } => {
                if self.len <= 1 || step <= 0.0 {
                    0.0
                } else {
                    sum * 0.5 * step
                }
            }
            Kind::Binf { inside, .. } => inside as f64 / self.len as f64,
            Kind::Tnear { at, .. } => start + at as f64 * step,
            Kind::None => f64::NAN,
        }
    }

    /// Whether CUSTOM_* folds.
    pub(super) fn folds(custom: u32) -> bool {
        matches!(
            custom,
            CUSTOM_MEAN | CUSTOM_MIN | CUSTOM_MAX | CUSTOM_TRAPZ | CUSTOM_BINF | CUSTOM_TNEAR
        )
    }
}

/// One elementwise step a folded range's samples take, as the machine takes it over the array.
#[derive(Clone, Copy, Debug)]
pub(super) enum Step {
    Function(u32),
    Negate,
    /// The sample, the operator, the constant.
    Right(u32, f64),
    /// The constant, the operator, the sample.
    Left(u32, f64),
}

/// A folded range: the run of ops from its array's first to the fold that the figure stands for, and how its samples
/// become the fold's values.
#[derive(Clone, Debug)]
pub(super) struct Site {
    /// The run's first and last op, counted in its expression's ops.
    pub(super) first: usize,
    pub(super) last: usize,
    pub(super) custom: u32,
    pub(super) args: [f64; 2],
    pub(super) steps: Vec<Step>,
}

/// What the evaluator does with a range part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Use {
    /// Every sample, each step.
    Samples,
    /// The first sample alone: the array is only read as a double.
    First,
    /// Folded, `Plan::sites[i]`.
    Folded(usize),
}

/// A value of the ops, as the plan follows them.
#[derive(Clone, Debug)]
enum Node {
    Constant(f64),
    /// A double or unknown, never an array.
    Scalar,
    /// One range's samples (part `part`) through elementwise steps; `pure` while every operand was a constant and
    /// every function pure, the steps then being `steps`.
    Range {
        part: usize,
        pure: bool,
        steps: Vec<Step>,
    },
    /// Any other array.
    Array,
}

/// Each range part's use, and the folded ones' sites.
#[derive(Clone, Debug, Default)]
pub(super) struct Plan {
    pub(super) uses: Vec<Use>,
    pub(super) sites: Vec<Site>,
}

impl Plan {
    pub(super) fn new(program: &Program) -> Self {
        let mut plan = Self {
            uses: vec![Use::Samples; program.parts.len()],
            sites: Vec::new(),
        };
        #[cfg(test)]
        if TEST_UNPLANNED.with(core::cell::Cell::get) {
            return plan;
        }
        for e in &program.entries {
            let ops = program.ops_of(e.op_offset, e.op_count);
            let base = e.part_offset as usize;
            // A part its ops read more than once keeps every sample.
            let once = |p: u32| {
                ops.iter()
                    .filter(|op| op.code == OP_PART && op.arg == p)
                    .count()
                    == 1
            };
            let ranged = |p: u32| program.parts[base + p as usize].kind == PART_RANGE && once(p);
            plan.follow(ops, &program.constants, base, &ranged);
        }
        plan
    }

    /// The ops of one expression followed as the machine runs them: each range's array where it goes.
    fn follow(
        &mut self,
        ops: &[ExpressionOp],
        constants: &[f64],
        base: usize,
        ranged: &dyn Fn(u32) -> bool,
    ) {
        // Each value on the stack, from the op it starts at.
        let mut stack: Vec<(usize, Node)> = Vec::new();
        for (i, op) in ops.iter().enumerate() {
            let node = match op.code {
                OP_NUMBER => (i, Node::Constant(constants[op.arg as usize])),
                OP_PART if ranged(op.arg) => (
                    i,
                    Node::Range {
                        part: base + op.arg as usize,
                        pure: true,
                        steps: Vec::new(),
                    },
                ),
                OP_FUNCTION | OP_NEGATE => {
                    let Some((at, x)) = stack.pop() else { return };
                    let step = if op.code == OP_NEGATE {
                        Step::Negate
                    } else {
                        Step::Function(op.arg)
                    };
                    let node = match x {
                        Node::Range { .. }
                            if op.arg == FUNCTION_RANDOM && op.code == OP_FUNCTION =>
                        {
                            Node::Array
                        }
                        Node::Range {
                            part,
                            pure,
                            mut steps,
                        } => {
                            steps.push(step);
                            Node::Range { part, pure, steps }
                        }
                        Node::Array => Node::Array,
                        Node::Constant(_) | Node::Scalar => Node::Scalar,
                    };
                    (at, node)
                }
                OP_ADD | OP_SUBTRACT | OP_MULTIPLY | OP_DIVIDE | OP_MODULO | OP_POWER => {
                    let (Some((_, right)), Some((at, left))) = (stack.pop(), stack.pop()) else {
                        return;
                    };
                    let code = op.code;
                    let node = match (left, right) {
                        (
                            Node::Range {
                                part,
                                pure,
                                mut steps,
                            },
                            Node::Constant(c),
                        ) => {
                            steps.push(Step::Right(code, c));
                            Node::Range { part, pure, steps }
                        }
                        (
                            Node::Constant(c),
                            Node::Range {
                                part,
                                pure,
                                mut steps,
                            },
                        ) => {
                            steps.push(Step::Left(code, c));
                            Node::Range { part, pure, steps }
                        }
                        (Node::Range { part, steps, .. }, Node::Scalar)
                        | (Node::Scalar, Node::Range { part, steps, .. }) => Node::Range {
                            part,
                            pure: false,
                            steps,
                        },
                        (Node::Range { .. } | Node::Array, _) | (_, Node::Array) => Node::Array,
                        _ => Node::Scalar,
                    };
                    (at, node)
                }
                OP_CUSTOM => {
                    let n = CUSTOM_ARGS[op.arg as usize];
                    if stack.len() < n {
                        return;
                    }
                    let args = stack.split_off(stack.len() - n);
                    let at = args[0].0;
                    self.consume(op.arg, at, i, &args);
                    (at, Node::Scalar)
                }
                _ => (i, Node::Scalar),
            };
            stack.push(node);
        }
        // The value the expression gives is read as a double.
        if let Some((_, Node::Range { part, .. })) = stack.pop() {
            self.uses[part] = Use::First;
        }
    }

    /// A custom function's arguments taken: an array argument folded, a double argument's range read at its first.
    fn consume(&mut self, custom: u32, first: usize, last: usize, args: &[(usize, Node)]) {
        let constant = |i: usize| match args.get(i) {
            Some((_, Node::Constant(c))) => Some(*c),
            _ => None,
        };
        for (i, (_, node)) in args.iter().enumerate() {
            let Node::Range { part, pure, steps } = node else {
                continue;
            };
            let doubles = matches!(custom, CUSTOM_LCLIP | CUSTOM_UCLIP) || i > 0;
            if doubles {
                self.uses[*part] = Use::First;
                continue;
            }
            let bounds = match custom {
                CUSTOM_BINF => constant(1).zip(constant(2)).map(|(a, b)| [a, b]),
                CUSTOM_TNEAR => constant(1).map(|a| [a, f64::NAN]),
                _ => Some([f64::NAN; 2]),
            };
            if let Some(args) = bounds
                && *pure
                && Fold::folds(custom)
            {
                self.uses[*part] = Use::Folded(self.sites.len());
                self.sites.push(Site {
                    first,
                    last,
                    custom,
                    args,
                    steps: steps.clone(),
                });
            }
        }
    }
}

/// A folded range's state over the branch: the start it was folded from, the samples kept, the series point the next
/// sample's search starts at and the next sample's time.
#[derive(Clone, Copy, Debug)]
pub(super) struct Kept {
    pub(super) start: f64,
    pub(super) count: usize,
    pub(super) at: usize,
    pub(super) next: f64,
    pub(super) fold: Fold,
}

impl Kept {
    pub(super) fn new(site: &Site, start: f64) -> Self {
        Self {
            start,
            count: 0,
            at: 0,
            next: start,
            fold: Fold::new(site.custom, site.args),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::evaluator::{Branch, Evaluator};
    use super::super::program::build;
    use super::*;
    use crate::layout::{
        CUSTOM_VAR, ExpressionEntry, ExpressionPart, FUNCTION_ABS, FUNCTION_LOG, FlightOptions,
        FlightRow, OP_BUILTIN, OP_EXPRESSION, PART_RANGE,
    };
    use crate::sim::environment::JavaRandom;
    use std::path::PathBuf;

    const T: ExpressionOp = ExpressionOp {
        code: OP_BUILTIN,
        arg: 0,
    };
    const H: ExpressionOp = ExpressionOp {
        code: OP_BUILTIN,
        arg: 1,
    };
    const VZ: u32 = 3;
    const VT: u32 = 6;

    fn op(code: u32, arg: u32) -> ExpressionOp {
        ExpressionOp { code, arg }
    }

    fn part(i: u32) -> ExpressionOp {
        op(OP_PART, i)
    }

    fn custom(f: u32) -> ExpressionOp {
        op(OP_CUSTOM, f)
    }

    /// A program put together expression by expression, the way the front end lays one out.
    #[derive(Default)]
    struct Programs {
        entries: Vec<ExpressionEntry>,
        parts: Vec<ExpressionPart>,
        ops: Vec<ExpressionOp>,
        constants: Vec<f64>,
        /// Each expression's parts' uses as the test expects them.
        want: Vec<Use>,
    }

    /// A range part: its series (OP_BUILTIN or OP_EXPRESSION, and which), its start's and its end's ops.
    struct Range(u32, u32, Vec<Op>, Vec<Op>, Use);

    /// An op or a constant.
    #[derive(Clone, Copy)]
    enum Op {
        O(ExpressionOp),
        C(f64),
    }

    impl Programs {
        fn ops(&mut self, ops: &[Op]) -> (u32, u32) {
            let at = self.ops.len() as u32;
            for o in ops {
                let o = match *o {
                    Op::O(o) => o,
                    Op::C(v) => {
                        self.constants.push(v);
                        op(OP_NUMBER, self.constants.len() as u32 - 1)
                    }
                };
                self.ops.push(o);
            }
            (at, ops.len() as u32)
        }

        fn add(&mut self, ops: &[Op], ranges: Vec<Range>) {
            let part_offset = self.parts.len() as u32;
            for Range(kind, series, start, end, want) in ranges {
                let (op_offset, op_count) = self.ops(&start);
                let (end_offset, end_count) = self.ops(&end);
                self.parts.push(ExpressionPart {
                    kind: PART_RANGE,
                    series_kind: kind,
                    series,
                    op_offset,
                    op_count,
                    end_offset,
                    end_count,
                    reserved: 0,
                });
                self.want.push(want);
            }
            let (op_offset, op_count) = self.ops(ops);
            self.entries.push(ExpressionEntry {
                op_offset,
                op_count,
                part_offset,
                part_count: self.parts.len() as u32 - part_offset,
            });
        }
    }

    use Op::{C, O};

    fn whole(series: u32, want: Use) -> Range {
        Range(OP_BUILTIN, series, vec![C(0.0)], vec![O(T)], want)
    }

    const FOLDED: Use = Use::Folded(usize::MAX);

    /// Every way a range is used: each reduction folded, raw and through steps; at its first sample; and every case
    /// left sampled in full.
    fn programs() -> Programs {
        let mut p = Programs::default();
        let (h, vz, vt) = (1, VZ, VT);
        let o = |code: u32, arg: u32| O(op(code, arg));
        let pt = |i: u32| O(part(i));
        let cu = |f: u32| O(custom(f));
        p.add(&[pt(0), cu(CUSTOM_MEAN)], vec![whole(h, FOLDED)]);
        p.add(&[pt(0), cu(CUSTOM_MIN)], vec![whole(h, FOLDED)]);
        p.add(&[pt(0), cu(CUSTOM_MAX)], vec![whole(vz, FOLDED)]);
        p.add(&[pt(0), cu(CUSTOM_TRAPZ)], vec![whole(vz, FOLDED)]);
        p.add(
            &[pt(0), C(2.0), o(OP_MULTIPLY, 0), cu(CUSTOM_TRAPZ)],
            vec![whole(h, FOLDED)],
        );
        p.add(&[pt(0), C(50.0), cu(CUSTOM_TNEAR)], vec![whole(h, FOLDED)]);
        p.add(
            &[pt(0), o(OP_NEGATE, 0), C(-50.0), cu(CUSTOM_TNEAR)],
            vec![whole(h, FOLDED)],
        );
        p.add(
            &[pt(0), C(10.0), C(50.0), cu(CUSTOM_BINF)],
            vec![whole(vt, FOLDED)],
        );
        p.add(
            &[
                pt(0),
                o(OP_FUNCTION, FUNCTION_ABS),
                C(1.0),
                C(5.0),
                cu(CUSTOM_BINF),
            ],
            vec![whole(vz, FOLDED)],
        );
        // NaN samples.
        p.add(
            &[
                pt(0),
                C(100.0),
                o(OP_SUBTRACT, 0),
                o(OP_FUNCTION, FUNCTION_LOG),
                cu(CUSTOM_MEAN),
            ],
            vec![whole(h, FOLDED)],
        );
        p.add(
            &[C(2.0), pt(0), o(OP_SUBTRACT, 0), cu(CUSTOM_MAX)],
            vec![whole(h, FOLDED)],
        );
        // Another fixed start, a moving one, a fixed end and one that comes back.
        p.add(
            &[pt(0), cu(CUSTOM_MEAN)],
            vec![Range(OP_BUILTIN, h, vec![C(2.0)], vec![O(T)], FOLDED)],
        );
        p.add(
            &[pt(0), cu(CUSTOM_MEAN)],
            vec![Range(
                OP_BUILTIN,
                h,
                vec![O(T), C(2.0), o(OP_SUBTRACT, 0)],
                vec![O(T)],
                FOLDED,
            )],
        );
        p.add(
            &[pt(0), cu(CUSTOM_TRAPZ)],
            vec![Range(OP_BUILTIN, vz, vec![C(0.0)], vec![C(3.0)], FOLDED)],
        );
        p.add(
            &[pt(0), cu(CUSTOM_MIN)],
            vec![Range(
                OP_BUILTIN,
                h,
                vec![C(0.0)],
                vec![C(10.0), O(T), o(OP_SUBTRACT, 0)],
                FOLDED,
            )],
        );
        // A bound drawing from `random`, which the fold must draw as before.
        p.add(
            &[pt(0), C(3.0), cu(CUSTOM_TNEAR)],
            vec![Range(
                OP_BUILTIN,
                h,
                vec![C(0.0), o(OP_FUNCTION, FUNCTION_RANDOM)],
                vec![O(T)],
                FOLDED,
            )],
        );
        // An earlier expression's series.
        p.add(
            &[pt(0), cu(CUSTOM_MEAN)],
            vec![Range(OP_EXPRESSION, 0, vec![C(0.0)], vec![O(T)], FOLDED)],
        );
        // Several folds in one expression.
        p.add(
            &[
                pt(0),
                cu(CUSTOM_MAX),
                pt(1),
                cu(CUSTOM_MIN),
                pt(2),
                cu(CUSTOM_MEAN),
                o(OP_MULTIPLY, 0),
                o(OP_SUBTRACT, 0),
            ],
            vec![whole(h, FOLDED), whole(vz, FOLDED), whole(h, FOLDED)],
        );
        // Read as a double: the first sample alone.
        p.add(
            &[pt(0), C(2.0), o(OP_MULTIPLY, 0)],
            vec![whole(h, Use::First)],
        );
        p.add(&[pt(0), O(H), o(OP_ADD, 0)], vec![whole(vt, Use::First)]);
        p.add(
            &[pt(0), C(5.0), cu(CUSTOM_LCLIP)],
            vec![whole(h, Use::First)],
        );
        p.add(&[pt(0)], vec![whole(h, Use::First)]);
        p.add(
            &[pt(0), C(-1.0), pt(1), cu(CUSTOM_BINF)],
            vec![whole(h, Use::Samples), whole(vz, Use::First)],
        );
        // Sampled in full: a bound that varies, an operand that varies, var, random over the samples, two ranges.
        p.add(
            &[pt(0), O(H), C(50.0), cu(CUSTOM_BINF)],
            vec![whole(vt, Use::Samples)],
        );
        p.add(
            &[pt(0), O(H), o(OP_ADD, 0), cu(CUSTOM_MEAN)],
            vec![whole(h, Use::Samples)],
        );
        p.add(&[pt(0), cu(CUSTOM_VAR)], vec![whole(h, Use::Samples)]);
        p.add(
            &[pt(0), o(OP_FUNCTION, FUNCTION_RANDOM), cu(CUSTOM_MEAN)],
            vec![whole(h, Use::Samples)],
        );
        p.add(
            &[pt(0), pt(1), o(OP_ADD, 0), cu(CUSTOM_MEAN)],
            vec![whole(h, Use::Samples), whole(vz, Use::Samples)],
        );
        p
    }

    /// A branch of `n` points from `t0`, the steps uneven, some times repeated, some values NaN.
    fn branch(seed: i64, t0: f64, n: usize) -> Vec<FlightRow> {
        let mut r = JavaRandom::new(seed);
        let mut t = t0;
        (0..n)
            .map(|i| {
                if r.next_double() > 0.06 {
                    t += 0.001 + 0.2 * r.next_double();
                }
                let mut row = FlightRow::nan();
                let nan =
                    |r: &mut JavaRandom, v: f64| if r.next_double() < 0.03 { f64::NAN } else { v };
                row.time = t;
                let noise = 40.0 * r.next_double();
                row.altitude = nan(&mut r, 300.0 * libm::sin(t / 9.0) + noise);
                row.velocity_z = nan(&mut r, 30.0 * libm::cos(t / 9.0) + (i % 7) as f64);
                row.velocity_total = libm::fabs(row.velocity_z) + 20.0 * r.next_double();
                row
            })
            .collect()
    }

    /// Each branch's expression values, every point posted as a flight posts it (each earlier point final first).
    fn flown(program: &Program, step: f64, branches: &[Vec<FlightRow>], planned: bool) -> Vec<u64> {
        TEST_UNPLANNED.with(|c| c.set(!planned));
        let mut e = Evaluator::new(program.clone(), step, 11);
        TEST_UNPLANNED.with(|c| c.set(false));
        let n = e.count();
        let mut out = Vec::new();
        for rows in branches {
            e.restart();
            let mut values = vec![f64::NAN; rows.len() * n];
            for (i, r) in rows.iter().enumerate() {
                if i > 0 {
                    e.feed(&rows[i - 1], &values[(i - 1) * n..i * n]);
                }
                let b = Branch {
                    last: r,
                    stored: u32::MAX,
                    present: i > 0,
                };
                e.post(&b, &mut values[i * n..(i + 1) * n]);
            }
            out.extend(values.iter().map(|v| v.to_bits()));
        }
        out
    }

    #[test]
    fn the_plan_folds_what_folds_and_samples_the_rest() {
        let p = programs();
        let program = build(&p.entries, &p.parts, &p.ops, &p.constants);
        let plan = Plan::new(&program);
        let uses: Vec<Use> = plan
            .uses
            .iter()
            .map(|u| match u {
                Use::Folded(_) => FOLDED,
                u => *u,
            })
            .collect();
        assert_eq!(uses, p.want);
        // Each site's run of ops ends at its fold.
        for (part, u) in plan.uses.iter().enumerate() {
            if let Use::Folded(i) = *u {
                let s = &plan.sites[i];
                let e = program
                    .entries
                    .iter()
                    .find(|e| {
                        (e.part_offset..e.part_offset + e.part_count).contains(&(part as u32))
                    })
                    .expect("an entry");
                let ops = program.ops_of(e.op_offset, e.op_count);
                assert_eq!(ops[s.last].code, OP_CUSTOM, "part {part}");
                // It starts at the range's part, or at a constant the samples are taken from.
                let left = s.steps.iter().any(|st| matches!(st, Step::Left(..)));
                assert_eq!(
                    ops[s.first].code,
                    if left { OP_NUMBER } else { OP_PART },
                    "part {part}"
                );
            }
        }
    }

    #[test]
    fn a_folded_range_gives_the_whole_array_s_figure_to_the_bit() {
        let p = programs();
        let program = build(&p.entries, &p.parts, &p.ops, &p.constants);
        let mut checked = 0;
        for (seed, n, step) in [
            (1, 300, 0.05),
            (2, 300, 0.01),
            (3, 120, 0.3),
            (4, 40, 0.05),
            (5, 2500, 0.05),
        ] {
            // A first branch, then a separated one carrying its first third, as a separation copies it.
            let first = branch(seed, 0.0, n);
            let mut second = first[..n / 3].to_vec();
            second.extend(branch(seed + 100, first[n / 3].time, n / 2));
            let branches = [first, second];
            let want = flown(&program, step, &branches, false);
            let have = flown(&program, step, &branches, true);
            assert_eq!(have.len(), want.len());
            for (i, (a, b)) in have.iter().zip(&want).enumerate() {
                let k = i % program.count();
                assert_eq!(
                    a, b,
                    "seed {seed}, step {step}: expression {k} at value {i}"
                );
            }
            checked += want.len();
        }
        assert!(checked > 0);
    }

    /// Every recorded flight and batch with expressions, flown with its ranges planned and sampled in full, to its
    /// maximum time and cut shorter: the same answers.
    #[test]
    fn every_recorded_flight_s_expressions_are_the_same_planned() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/flights");
        let mut names: Vec<String> = std::fs::read_dir(&dir)
            .expect("recorded flights")
            .filter_map(|e| {
                e.ok()?
                    .file_name()
                    .into_string()
                    .ok()?
                    .strip_suffix(".options.bin")
                    .map(str::to_string)
            })
            .collect();
        names.sort();
        let at = core::mem::offset_of!(FlightOptions, max_time);
        let mut flights = 0;
        for name in names {
            let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
            let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
            let Some(program) = crate::sim::flight::Settings::read(&options)
                .ok()
                .and_then(|s| s.expressions)
            else {
                continue;
            };
            let plan = Plan::new(&program);
            assert!(
                plan.uses.iter().any(|u| matches!(u, Use::Folded(_))),
                "{name}: nothing folded"
            );
            for max_time in [f64::NAN, 0.5, 2.0, 5.0, 12.0, 40.0] {
                let mut o = options.clone();
                if !max_time.is_nan() {
                    o[at..at + 8].copy_from_slice(&max_time.to_le_bytes());
                }
                let fly = |planned: bool| {
                    TEST_UNPLANNED.with(|c| c.set(!planned));
                    let out = crate::flight(&model, &o);
                    TEST_UNPLANNED.with(|c| c.set(false));
                    out
                };
                assert!(fly(true) == fly(false), "{name} to {max_time} s");
            }
            flights += 1;
        }
        assert!(
            flights >= 2,
            "too few recorded flights calculate expressions"
        );
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/batches");
        let name = "two-stage-high-power-rocket-expressions";
        let model = std::fs::read(dir.join(format!("{name}.models.bin"))).expect("models");
        let samples = std::fs::read(dir.join(format!("{name}.samples.bin"))).expect("samples");
        let h: crate::layout::BatchHeader =
            unsafe { core::ptr::read_unaligned(samples.as_ptr().cast()) };
        let size = crate::batch_size(h.sample_count as usize, h.expression_count as usize)
            .expect("a size");
        let fly = |planned: bool| {
            TEST_UNPLANNED.with(|c| c.set(!planned));
            let mut out = vec![0u8; size];
            crate::batch(&model, &samples, &mut out);
            TEST_UNPLANNED.with(|c| c.set(false));
            out
        };
        assert!(fly(true) == fly(false), "{name}");
    }
}
