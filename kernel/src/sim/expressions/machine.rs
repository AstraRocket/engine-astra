//! exp4j's calculation: the stack machine over a program's ops, its operators and functions, and OpenRocket's own
//! functions over arrays.
use super::fold::{Fold, Step};
use crate::layout::{
    CUSTOM_LCLIP, CUSTOM_RMS, CUSTOM_STDEV, CUSTOM_TNEAR, CUSTOM_UCLIP, CUSTOM_VAR, ExpressionOp,
    FUNCTION_ABS, FUNCTION_ACOS, FUNCTION_ASIN, FUNCTION_ATAN, FUNCTION_CBRT, FUNCTION_CEIL,
    FUNCTION_COS, FUNCTION_COSH, FUNCTION_EXP, FUNCTION_EXPM1, FUNCTION_FLOOR, FUNCTION_LOG,
    FUNCTION_LOG10, FUNCTION_RANDOM, FUNCTION_ROUND, FUNCTION_SIN, FUNCTION_SINH, FUNCTION_SQRT,
    FUNCTION_TAN, FUNCTION_TANH, OP_ADD, OP_BUILTIN, OP_CUSTOM, OP_DIVIDE, OP_EXPRESSION,
    OP_FUNCTION, OP_MODULO, OP_MULTIPLY, OP_NEGATE, OP_NUMBER, OP_PART, OP_POWER, OP_SUBTRACT,
    OP_UNKNOWN,
};
use crate::sim::environment::JavaRandom;

/// Each custom function's argument count, by CUSTOM_*.
pub(super) const CUSTOM_ARGS: [usize; 11] = [1, 1, 1, 1, 1, 1, 2, 2, 3, 1, 2];

/// A value on the calculation's stack: exp4j's Variable as a double, an array (a range's samples, or what a calculation
/// over them gives: no start or step), or the placeholder of an unknown one. An array's values are in the arena.
#[derive(Clone, Copy, Debug)]
pub(super) enum V {
    D(f64),
    A {
        at: usize,
        len: usize,
        start: f64,
        step: f64,
    },
    U,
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

/// The calculation's stack and the arena its arrays live in, and `random`'s generator.
pub(super) struct Machine {
    pub(super) stack: Vec<V>,
    pub(super) arena: Vec<f64>,
    pub(super) random: JavaRandom,
}

impl Machine {
    fn pop(&mut self) -> V {
        // A program is checked to have its operands when it is read.
        self.stack.pop().unwrap_or(V::U)
    }

    /// Variable.getDoubleValue: an array's first value, NaN for an unknown one.
    pub(super) fn double(&self, v: V) -> f64 {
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
            FUNCTION_SQRT => f64::sqrt(x),
            FUNCTION_TAN => libm::tan(x),
            FUNCTION_TANH => libm::tanh(x),
            FUNCTION_LOG10 => libm::log10(x),
            _ => f64::NAN,
        }
    }

    /// One elementwise step of a folded range's sample, as `apply_function` or `apply_operator` takes it over the
    /// array.
    pub(super) fn step(&mut self, s: Step, x: f64) -> f64 {
        match s {
            Step::Function(f) => self.function(f, x),
            Step::Negate => Self::operate(OP_NEGATE, x, f64::NAN),
            Step::Right(code, c) => Self::operate(code, x, c),
            Step::Left(code, c) => Self::operate(code, c, x),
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
            CUSTOM_VAR => variance(self.slice(a, &mut one)),
            CUSTOM_STDEV => f64::sqrt(variance(self.slice(a, &mut one))),
            CUSTOM_RMS => {
                let v = self.slice(a, &mut one);
                let m = mean(v);
                let s = f64::sqrt(variance(v));
                f64::sqrt(m * m + s * s)
            }
            CUSTOM_LCLIP => {
                let (val, clip) = (self.double(a), self.double(b));
                if val < clip { clip } else { val }
            }
            CUSTOM_UCLIP => {
                let (val, clip) = (self.double(a), self.double(b));
                if val > clip { clip } else { val }
            }
            // ArrayUtils.mean, min, max, binf, trapz (over a range's samples, a step apart) and tnear (the time of
            // the first sample nearest the value), along the array (sim/expressions/fold.rs).
            _ if Fold::folds(f) => {
                let constants = if f == CUSTOM_TNEAR {
                    [self.double(b), f64::NAN]
                } else {
                    [self.double(b), self.double(c)]
                };
                let mut fold = Fold::new(f, constants);
                let (start, step) = match a {
                    V::A { start, step, .. } => (start, step),
                    _ => (f64::NAN, f64::NAN),
                };
                for &x in self.slice(a, &mut one) {
                    fold.add(x);
                }
                fold.finish(start, step)
            }
            _ => f64::NAN,
        }
    }

    /// PostfixExpression.calculate: the ops over the stack, each variable read by `read` (OP_BUILTIN, OP_EXPRESSION,
    /// OP_PART), the value left on top. Each of `folded` (its first op, its last op and its figure, in op order) stands
    /// for that run of ops: a folded range's (sim/expressions/fold.rs), which leaves the figure on the stack.
    pub(super) fn run(
        &mut self,
        ops: &[ExpressionOp],
        constants: &[f64],
        read: &dyn Fn(u32, u32) -> V,
        folded: &[(usize, usize, f64)],
    ) -> V {
        self.stack.clear();
        let mut folded = folded.iter().peekable();
        let mut i = 0;
        while let Some(op) = ops.get(i) {
            if let Some(&&(first, last, figure)) = folded.peek()
                && first == i
            {
                folded.next();
                self.stack.push(V::D(figure));
                i = last + 1;
                continue;
            }
            i += 1;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{CUSTOM_BINF, CUSTOM_MAX, CUSTOM_MEAN, CUSTOM_MIN, CUSTOM_TRAPZ};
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
        let v = m.run(ops, constants, &read, &[]);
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
}
