//! The built-in types an expression reads (layout's EXPRESSION_TYPES) and where a series' values come from.
use crate::layout::{EXPRESSION_TYPES, FlightRow};

/// `tc`'s place in EXPRESSION_SYMBOLS.
pub(super) const CLOCK: u32 = 70;

/// Where a series' values come from: a built-in type, or an expression of the flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Source {
    Builtin(u32),
    Expression(u32),
    Never,
}

/// The value of a type at a point: a built-in type's column, or an expression's value there.
pub(super) fn value_of(s: Source, row: &FlightRow, values: &[f64]) -> f64 {
    match s {
        Source::Builtin(i) => (EXPRESSION_TYPES[i as usize].1)(row),
        Source::Expression(k) => values[k as usize],
        Source::Never => f64::NAN,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{EXPRESSION_SYMBOLS, STORED_NEVER};

    #[test]
    fn the_symbol_table_is_the_layout_s() {
        assert_eq!(EXPRESSION_TYPES.len(), EXPRESSION_SYMBOLS.len());
        for (i, (symbol, _, _)) in EXPRESSION_TYPES.iter().enumerate() {
            assert_eq!(EXPRESSION_SYMBOLS[i], *symbol, "symbol {i}");
        }
        assert_eq!(EXPRESSION_SYMBOLS[CLOCK as usize], "tc");
        assert_eq!(EXPRESSION_SYMBOLS[51], "CζΨ");
        assert_eq!(EXPRESSION_TYPES[51].2, STORED_NEVER);
    }

    #[test]
    fn each_type_reads_its_own_column() {
        // A few columns of a point set apart: each type reads back the column its symbol names.
        let mut row = FlightRow::nan();
        row.time = 1.0;
        row.altitude = 2.0;
        row.speed_of_sound = 3.0;
        row.computation_time = 4.0;
        let value = |symbol: &str| {
            let i = EXPRESSION_SYMBOLS
                .iter()
                .position(|s| *s == symbol)
                .expect(symbol);
            value_of(Source::Builtin(i as u32), &row, &[])
        };
        assert_eq!(
            [value("t"), value("h"), value("Vs"), value("tc")],
            [1.0, 2.0, 3.0, 4.0]
        );
        assert!(value("CζΨ").is_nan());
        assert_eq!(value_of(Source::Expression(1), &row, &[5.0, 6.0]), 6.0);
        assert!(value_of(Source::Never, &row, &[]).is_nan());
    }
}
