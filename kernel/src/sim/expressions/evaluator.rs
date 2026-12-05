//! CustomExpressionSimulationListener: each expression evaluated after a step, and the replay of a recorded branch.
use super::builtins::{Source, value_of};
use super::fold::{Kept, Plan, Use};
use super::machine::{Machine, V};
use super::program::Program;
use super::series::Series;
use crate::aero::math::clamp;
use crate::layout::{
    EXPRESSION_TYPES, FlightRow, OP_BUILTIN, OP_EXPRESSION, OP_PART, PART_INDEX, ReplayPoint,
    STORED_NEVER,
};
use crate::sim::environment::JavaRandom;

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
    /// What each range part does (sim/expressions/fold.rs), and each folded one's state over the branch.
    plan: Plan,
    kept: Vec<Option<Kept>>,
    /// The folded ranges' figures for the expression being evaluated: each one's first and last op and its figure.
    folded: Vec<(usize, usize, f64)>,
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
        let plan = Plan::new(&program);
        Self {
            series: vec![Series::default(); program.sources.len()],
            part_values: vec![V::U; most_parts],
            kept: vec![None; plan.sites.len()],
            folded: Vec::new(),
            plan,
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
        self.kept.fill(None);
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
                let bits = EXPRESSION_TYPES[i as usize].2;
                bits != STORED_NEVER && b.stored & bits == bits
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
        self.folded.clear();
        let entry = self.program.entries[k];
        for p in 0..entry.part_count as usize {
            let part_index = entry.part_offset as usize + p;
            self.part_values[p] = if self.program.parts[part_index].kind == PART_INDEX {
                self.index(part_index, k, b, values)
            } else {
                match self.plan.uses[part_index] {
                    Use::Samples => self.range(part_index, k, b, values, false),
                    Use::First => self.range(part_index, k, b, values, true),
                    // The figure stands for the fold's ops; with no samples the ops run on the unknown.
                    Use::Folded(site) => {
                        if let Some(figure) = self.fold(part_index, site, k, b, values) {
                            let s = &self.plan.sites[site];
                            self.folded.push((s.first, s.last, figure));
                        }
                        V::U
                    }
                }
            };
        }
        self.folded.sort_unstable_by_key(|f| f.0);
        let parts = &self.part_values[..entry.part_count as usize];
        let read = |code: u32, arg: u32| -> V {
            match code {
                OP_PART => parts[arg as usize],
                _ => Self::variable(code, arg, k, b, values),
            }
        };
        let ops = self.program.ops_of(entry.op_offset, entry.op_count);
        let v = self
            .machine
            .run(ops, &self.program.constants, &read, &self.folded);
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
        let v = self.machine.run(ops, &self.program.constants, &read, &[]);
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

    /// RangeExpression.evaluate's window: its start, at least 0, and its sample count, a time step apart to its end
    /// (at most the branch's last time), as ArrayUtils.range counts them; None, for an unknown, while the branch lacks
    /// the type, for a range that runs backward, and for one with no samples.
    fn window(&mut self, p: usize, k: usize, b: &Branch, values: &[f64]) -> Option<(f64, usize)> {
        let part = self.program.parts[p];
        let source = self.program.sources[self.program.part_series[p]];
        if !Self::has(source, b, k) {
            return None;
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
            return None;
        }
        let mut size = 0;
        if self.step > 0.0 && !start.is_nan() && !end.is_nan() {
            let count = libm::floor((end - start) / self.step) + 1.0;
            if count > 0.0 {
                // (int) count.
                size = if count >= 2_147_483_647.0 {
                    2_147_483_647
                } else {
                    count as usize
                };
            }
        }
        (size > 0).then_some((start, size))
    }

    /// RangeExpression.evaluate: the series' samples a time step apart from the window's start (ArrayUtils.range adds
    /// the step to the time before), or its first sample alone where the array is only read as a double.
    fn range(&mut self, p: usize, k: usize, b: &Branch, values: &[f64], first: bool) -> V {
        let Some((start, size)) = self.window(p, k, b, values) else {
            return V::U;
        };
        let step = self.step;
        self.times.clear();
        if first {
            self.times.push(start);
        } else {
            let mut x = start;
            for _ in 0..size {
                self.times.push(x);
                x += step;
            }
        }
        let slot = self.program.part_series[p];
        let source = self.program.sources[slot];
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

    /// A folded range's figure (sim/expressions/fold.rs): the samples that will not change again folded into what is
    /// kept, then the rest folded on a copy, over the branch's last point laid on the series; None with no samples.
    fn fold(&mut self, p: usize, site: usize, k: usize, b: &Branch, values: &[f64]) -> Option<f64> {
        let (start, size) = self.window(p, k, b, values)?;
        let step = self.step;
        let slot = self.program.part_series[p];
        let source = self.program.sources[slot];
        let s = &self.plan.sites[site];
        let machine = &mut self.machine;
        let series = &mut self.series[slot];
        // Another start samples at other times, and fewer samples fold less: either starts over.
        let kept = match &mut self.kept[site] {
            Some(kept) if kept.start.to_bits() == start.to_bits() && kept.count <= size => kept,
            other => other.insert(Kept::new(s, start)),
        };
        let mut take = |x: f64| s.steps.iter().fold(x, |x, &st| machine.step(st, x));
        let settled = series.settled();
        while kept.count < size && kept.next <= settled {
            let y = take(series.sample(&mut kept.at, kept.next));
            kept.fold.add(y);
            kept.count += 1;
            kept.next += step;
        }
        let (mut fold, mut at, mut x) = (kept.fold, kept.at, kept.next);
        let laid = series.lay(b.last.time, value_of(source, b.last, values));
        for _ in kept.count..size {
            let y = take(series.sample(&mut at, x));
            fold.add(y);
            x += step;
        }
        series.lift(laid);
        // trapz and tnear read the array's start and step, which a calculation over the samples leaves NaN.
        Some(if s.steps.is_empty() {
            fold.finish(start, step)
        } else {
            fold.finish(f64::NAN, f64::NAN)
        })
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
