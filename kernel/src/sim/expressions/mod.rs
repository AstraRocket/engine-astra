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
//! A range over the whole flight is folded as it grows rather than sampled again in full each step, to the same bits
//! (`fold`).
//!
//! The front end (engine-astra/ts/expressions/) parses each formula as exp4j does and writes its postfix order as ops
//! (layout `ExpressionOp`); a formula that does not compute with every variable unknown is never flown, so a program
//! here never runs out of operands. Every function goes through `libm`, never the host's math.
mod builtins;
mod evaluator;
mod fold;
mod machine;
mod program;
mod reduce;
mod series;

pub(crate) use evaluator::{Branch, Evaluator, replay};
pub(crate) use program::Program;
pub(crate) use reduce::Reducer;
pub use reduce::reduce;
