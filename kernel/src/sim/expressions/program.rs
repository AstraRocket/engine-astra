//! The program the front end compiled: its tables read and checked, and the series its parts read.
use super::builtins::{CLOCK, Source};
use super::machine::CUSTOM_ARGS;
use crate::bytes::{read_at, read_table};
use crate::layout::{
    EXPRESSION_TYPES, ExpressionEntry, ExpressionOp, ExpressionPart, ExpressionSet, OP_ADD,
    OP_BUILTIN, OP_CUSTOM, OP_DIVIDE, OP_EXPRESSION, OP_FUNCTION, OP_MODULO, OP_MULTIPLY,
    OP_NEGATE, OP_NUMBER, OP_PART, OP_POWER, OP_SUBTRACT, OP_UNKNOWN, PART_INDEX, PART_RANGE,
    STATUS_BAD_OPTIONS,
};
use core::mem::size_of;

/// Function codes exp4j knows (FUNCTION_* run 0 to 19).
const FUNCTIONS: u32 = 20;

/// The flight's expressions as the front end compiled them.
#[derive(Clone, Debug)]
pub struct Program {
    pub(super) entries: Vec<ExpressionEntry>,
    pub(super) parts: Vec<ExpressionPart>,
    ops: Vec<ExpressionOp>,
    pub(super) constants: Vec<f64>,
    /// Each distinct series the parts read, and each part's.
    pub(super) sources: Vec<Source>,
    pub(super) part_series: Vec<usize>,
    /// Whether any expression reads the computation time, the only reason a flight reads the host's clock.
    pub reads_clock: bool,
}

impl Program {
    /// The ExpressionSet at `at` and its rows; STATUS_BAD_OPTIONS for a short buffer or a program that would read
    /// outside its tables or run out of operands.
    pub fn read(bytes: &[u8], at: usize) -> Result<Self, u32> {
        let bad = STATUS_BAD_OPTIONS;
        let set: ExpressionSet = read_at(bytes, at).ok_or(bad)?;
        // The set fit, so the offset past it does not overflow; read_table moves past each table it reads.
        let mut at = at + size_of::<ExpressionSet>();
        let entries: Vec<ExpressionEntry> =
            read_table(bytes, &mut at, set.expression_count).ok_or(bad)?;
        let parts: Vec<ExpressionPart> = read_table(bytes, &mut at, set.part_count).ok_or(bad)?;
        let ops: Vec<ExpressionOp> = read_table(bytes, &mut at, set.op_count).ok_or(bad)?;
        let constants: Vec<f64> = read_table(bytes, &mut at, set.constant_count).ok_or(bad)?;
        let count = entries.len() as u32;
        let source = |kind: u32, index: u32| match kind {
            OP_BUILTIN if (index as usize) < EXPRESSION_TYPES.len() => Some(Source::Builtin(index)),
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
                OP_BUILTIN => (0, (op.arg as usize) < EXPRESSION_TYPES.len()),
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

    pub(super) fn ops_of(&self, offset: u32, count: u32) -> &[ExpressionOp] {
        // Checked when the program was read.
        self.ops_at(offset, count).unwrap_or(&[])
    }

    /// How many expressions the flight calculates.
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// Whether any expression has an index or range, which read the branch's earlier points.
    pub(super) fn has_series(&self) -> bool {
        !self.sources.is_empty()
    }
}

/// A test's program from its tables, read and checked as a flight's.
#[cfg(test)]
pub(super) fn build(
    entries: &[ExpressionEntry],
    parts: &[ExpressionPart],
    ops: &[ExpressionOp],
    constants: &[f64],
) -> Program {
    fn rows<T: Copy>(out: &mut Vec<u8>, v: &[T]) {
        // SAFETY: plain repr(C) layout rows, read back as bytes.
        out.extend_from_slice(unsafe {
            core::slice::from_raw_parts(v.as_ptr().cast::<u8>(), core::mem::size_of_val(v))
        });
    }
    let mut bytes = Vec::new();
    let head = ExpressionSet {
        expression_count: entries.len() as u32,
        part_count: parts.len() as u32,
        op_count: ops.len() as u32,
        constant_count: constants.len() as u32,
    };
    rows(&mut bytes, &[head]);
    rows(&mut bytes, entries);
    rows(&mut bytes, parts);
    rows(&mut bytes, ops);
    rows(&mut bytes, constants);
    Program::read(&bytes, 0).expect("a program")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn op(code: u32, arg: u32) -> ExpressionOp {
        ExpressionOp { code, arg }
    }

    fn c(i: u32) -> ExpressionOp {
        op(OP_NUMBER, i)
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
}
