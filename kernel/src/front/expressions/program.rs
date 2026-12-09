//! The custom expressions a flight calculates, compiled into the kernel's program (layout ExpressionSet): each
//! expression that flies, its formula and each part's formulas in exp4j's postfix order, every variable resolved to the
//! flight's type it reads (a built-in type, an earlier expression, or a type no branch ever has) and every part's hash
//! to the part it stands for.
use super::check::{Expression, ExpressionSpec, Part, read_list};
use super::formula::{Token, operator_code};
use crate::bytes::write_at;
use crate::layout::{
    EXPRESSION_SYMBOLS, ExpressionEntry, ExpressionOp, ExpressionPart, ExpressionSet, OP_BUILTIN,
    OP_CUSTOM, OP_EXPRESSION, OP_FUNCTION, OP_NUMBER, OP_PART, OP_UNKNOWN, PART_INDEX, PART_RANGE,
};
use core::mem::size_of;

type Op = (u32, u32);

#[derive(Clone, Copy)]
struct Run {
    offset: u32,
    count: u32,
}

struct Writer<'a> {
    /// The flown expressions' symbols, in order: OP_EXPRESSION's argument indexes them.
    flown: &'a [String],
    entries: Vec<ExpressionEntry>,
    parts: Vec<ExpressionPart>,
    ops: Vec<Op>,
    constants: Vec<f64>,
}

impl Writer<'_> {
    /// A type of the document as expression `k` reads it: a built-in type, an earlier expression that flies, or a type
    /// no branch ever has (an expression of the document that does not fly).
    fn kind(&self, name: &str, k: usize) -> Op {
        if let Some(i) = EXPRESSION_SYMBOLS.iter().position(|s| *s == name) {
            return (OP_BUILTIN, i as u32);
        }
        match self.flown.iter().position(|s| s == name) {
            Some(j) if j < k => (OP_EXPRESSION, j as u32),
            _ => (OP_UNKNOWN, 0),
        }
    }

    /// A formula's postfix tokens as ops, each variable a part (`parts`, by hash) or a type of the document.
    fn emit(
        &mut self,
        tokens: Option<&[Token]>,
        k: usize,
        parts: &[(String, Op)],
    ) -> Result<Run, String> {
        let offset = self.ops.len() as u32;
        for t in tokens.unwrap_or(&[]) {
            let op = match t {
                Token::Number(v) => {
                    self.constants.push(*v);
                    (OP_NUMBER, self.constants.len() as u32 - 1)
                }
                Token::Variable(name) => match parts.iter().rev().find(|(h, _)| h == name) {
                    Some((_, op)) => *op,
                    None => self.kind(name, k),
                },
                Token::Function(code) => (OP_FUNCTION, *code),
                Token::Custom { code, .. } => (OP_CUSTOM, *code),
                Token::Operator(op) => (operator_code(*op), 0),
                // A formula with a bracket left in its postfix order does not compute, and never flies.
                _ => {
                    return Err(
                        "astra: a custom expression that does not compute was compiled".to_string(),
                    );
                }
            };
            self.ops.push(op);
        }
        Ok(Run {
            offset,
            count: self.ops.len() as u32 - offset,
        })
    }

    /// Expression `k`: its parts in order, then its formula, each hash read as the last part that stands as it.
    fn add(&mut self, e: &Expression, k: usize) -> Result<(), String> {
        let part_offset = self.parts.len() as u32;
        for p in &e.parts {
            let row = match p {
                Part::Index {
                    symbol,
                    tokens,
                    parts,
                    ..
                } => {
                    let series = self.kind(symbol, k);
                    // A part inside an index is never given a value.
                    let nested: Vec<(String, Op)> = parts
                        .iter()
                        .map(|q| (q.hash().to_string(), (OP_UNKNOWN, 0)))
                        .collect();
                    let ops = self.emit(tokens.as_deref(), k, &nested)?;
                    ExpressionPart {
                        kind: PART_INDEX,
                        series_kind: series.0,
                        series: series.1,
                        op_offset: ops.offset,
                        op_count: ops.count,
                        end_offset: 0,
                        end_count: 0,
                        reserved: 0,
                    }
                }
                Part::Range {
                    symbol, start, end, ..
                } => {
                    let series = self.kind(symbol, k);
                    let ops = self.emit(start.as_deref(), k, &[])?;
                    let end = self.emit(end.as_deref(), k, &[])?;
                    ExpressionPart {
                        kind: PART_RANGE,
                        series_kind: series.0,
                        series: series.1,
                        op_offset: ops.offset,
                        op_count: ops.count,
                        end_offset: end.offset,
                        end_count: end.count,
                        reserved: 0,
                    }
                }
            };
            self.parts.push(row);
        }
        let by_hash: Vec<(String, Op)> = e
            .parts
            .iter()
            .enumerate()
            .map(|(i, p)| (p.hash().to_string(), (OP_PART, i as u32)))
            .collect();
        let ops = self.emit(e.tokens.as_deref(), k, &by_hash)?;
        self.entries.push(ExpressionEntry {
            op_offset: ops.offset,
            op_count: ops.count,
            part_offset,
            part_count: e.parts.len() as u32,
        });
        Ok(())
    }

    fn bytes(self) -> Vec<u8> {
        let size = size_of::<ExpressionSet>()
            + self.entries.len() * size_of::<ExpressionEntry>()
            + self.parts.len() * size_of::<ExpressionPart>()
            + self.ops.len() * size_of::<ExpressionOp>()
            + self.constants.len() * 8;
        let mut out = vec![0u8; size];
        let mut at = 0;
        let mut put = |out: &mut Vec<u8>, bytes: usize, f: &dyn Fn(&mut [u8], usize)| {
            f(out, at);
            at += bytes;
        };
        let set = ExpressionSet {
            expression_count: self.entries.len() as u32,
            part_count: self.parts.len() as u32,
            op_count: self.ops.len() as u32,
            constant_count: self.constants.len() as u32,
        };
        put(&mut out, size_of::<ExpressionSet>(), &|o, a| {
            write_at(o, a, set)
        });
        for e in &self.entries {
            put(&mut out, size_of::<ExpressionEntry>(), &|o, a| {
                write_at(o, a, *e)
            });
        }
        for p in &self.parts {
            put(&mut out, size_of::<ExpressionPart>(), &|o, a| {
                write_at(o, a, *p)
            });
        }
        for &(code, arg) in &self.ops {
            put(&mut out, size_of::<ExpressionOp>(), &|o, a| {
                write_at(o, a, ExpressionOp { code, arg })
            });
        }
        for &c in &self.constants {
            put(&mut out, 8, &|o, a| write_at(o, a, c));
        }
        out
    }
}

/// The expressions a flight calculates: the kernel's program (None when none of the list flies), and the symbols of
/// those that fly, in its order.
pub struct CompiledExpressions {
    pub program: Option<Vec<u8>>,
    pub symbols: Vec<String>,
}

/// The list read as api/Expressions reads it, the expressions with no fault compiled for the kernel, in list order.
pub fn compile_expressions(list: &[ExpressionSpec]) -> Result<CompiledExpressions, String> {
    let (_, flown) = read_list(list);
    let symbols: Vec<String> = flown.iter().map(|e| e.symbol.clone()).collect();
    if flown.is_empty() {
        return Ok(CompiledExpressions {
            program: None,
            symbols,
        });
    }
    let mut writer = Writer {
        flown: &symbols,
        entries: Vec::new(),
        parts: Vec::new(),
        ops: Vec::new(),
        constants: Vec::new(),
    };
    for (k, e) in flown.iter().enumerate() {
        writer.add(e, k)?;
    }
    let program = writer.bytes();
    Ok(CompiledExpressions {
        program: Some(program),
        symbols,
    })
}
