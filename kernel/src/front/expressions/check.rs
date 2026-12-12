//! Custom expressions as OpenRocket checks them: the facade's api/Expressions (what is wrong with each symbol and
//! formula, in list order, each formula reading the expressions before it) over CustomExpression, its IndexExpression
//! (`h[2.5]`) and RangeExpression (`h[1:3]`).
use super::formula::{Token, build_formula, computes, is_letter, java_trim};
use crate::front::math::java_string_hash;
use crate::layout::EXPRESSION_SYMBOLS;

/// What the host sends of each expression.
#[derive(Clone, Debug, Default)]
pub struct ExpressionSpec {
    pub symbol: String,
    pub expression: String,
}

/// What is wrong with an expression's symbol or formula: the facade's codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Empty,
    Characters,
    Function,
    Taken,
    Formula,
}

impl Fault {
    pub fn code(self) -> &'static str {
        match self {
            Fault::Empty => "empty",
            Fault::Characters => "characters",
            Fault::Function => "function",
            Fault::Taken => "taken",
            Fault::Formula => "formula",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExpressionFault {
    pub symbol: Option<Fault>,
    pub expression: Option<Fault>,
}

/// api/Expressions.EXP4J_FUNCTIONS.
const EXP4J_FUNCTIONS: [&str; 20] = [
    "abs", "acos", "asin", "atan", "cbrt", "ceil", "cos", "cosh", "exp", "expm1", "floor", "round",
    "random", "log", "sin", "sinh", "sqrt", "tan", "tanh", "log10",
];

/// Functions.AVAILABLE_OPERATORS' function names (the keys before their bracket).
const OPERATOR_FUNCTIONS: [&str; 31] = [
    "abs", "ceil", "floor", "sqrt", "cbrt", "exp", "log", "sin", "cos", "tan", "asin", "acos",
    "atan", "sinh", "cosh", "tanh", "log10", "round", "random", "expm1", "mean", "min", "max",
    "var", "rms", "stdev", "lclip", "uclip", "binf", "trapz", "tnear",
];

/// CustomExpression.hash: the variable an index or range stands as, `$` and the sum's digits shifted to letters.
fn hash_of(expression: &str, symbol: &str) -> String {
    let sum = java_string_hash(expression).wrapping_add(java_string_hash(symbol));
    let mut out = String::from("$");
    for c in sum.to_string().chars() {
        let base = if c == '-' { 48 } else { c as u32 };
        out.push(char::from_u32(base + 17).unwrap());
    }
    out
}

/// StringUtils.isEmpty: nothing but what String.trim removes.
fn is_empty(s: &str) -> bool {
    java_trim(s).is_empty()
}

/// ExpressionBuilder.build, or None where it throws.
fn build(text: &str, variables: &[&str]) -> Option<Vec<Token>> {
    build_formula(text, variables).ok()
}

/// An index or range: the variable it stands as in its formula and whether it computes.
pub enum Part {
    /// IndexExpression: the series at the time its formula gives. The parts inside its formula are never evaluated.
    Index {
        hash: String,
        symbol: String,
        tokens: Option<Vec<Token>>,
        parts: Vec<Part>,
    },
    /// RangeExpression: the series' samples from its start to its end, a time step apart.
    Range {
        hash: String,
        symbol: String,
        start: Option<Vec<Token>>,
        end: Option<Vec<Token>>,
    },
}

impl Part {
    pub fn hash(&self) -> &str {
        match self {
            Part::Index { hash, .. } | Part::Range { hash, .. } => hash,
        }
    }

    fn index(text: &str, symbol: &str, doc: &[String]) -> Part {
        let hash = hash_of(text, symbol);
        // Built while its symbol is still empty: every symbol of the document is a variable.
        let mut parts = Vec::new();
        let substituted = substitute(text, doc, doc, &mut parts);
        let mut vars: Vec<&str> = doc.iter().map(String::as_str).collect();
        vars.extend(parts.iter().map(Part::hash));
        let tokens = build(&substituted, &vars);
        Part::Index {
            hash,
            symbol: symbol.to_string(),
            tokens,
            parts,
        }
    }

    fn range(start: &str, end: &str, symbol: &str, doc: &[String]) -> Part {
        let from = if is_empty(start) { "0" } else { start };
        let to = if is_empty(end) { "t" } else { end };
        let hash = hash_of(&format!("{symbol}{from}{to}"), symbol);
        // Its own symbol is no variable of its bounds.
        let symbols: Vec<&str> = doc
            .iter()
            .map(String::as_str)
            .filter(|s| *s != symbol)
            .collect();
        Part::Range {
            hash,
            symbol: symbol.to_string(),
            start: build(from, &symbols),
            end: build(to, &symbols),
        }
    }

    pub fn computes(&self) -> bool {
        match self {
            Part::Index { tokens, parts, .. } => {
                computes(tokens.as_deref()) && parts.iter().all(Part::computes)
            }
            Part::Range { start, end, .. } => {
                computes(start.as_deref()) && computes(end.as_deref())
            }
        }
    }
}

/// Each of `symbols`, in their order, that the text continues with at `at` and that a `[` follows.
fn symbol_then_bracket<'a>(
    text: &str,
    at: usize,
    symbols: &'a [String],
) -> impl Iterator<Item = &'a str> {
    let rest = &text[at..];
    symbols
        .iter()
        .filter_map(move |s| rest.starts_with(s.as_str()).then_some(s.as_str()))
        .filter(move |s| rest[s.len()..].starts_with('['))
}

/// `(symbols)\[[^:]*?\]` at `at`: where the match ends.
fn index_at(text: &str, at: usize, symbols: &[String]) -> Option<usize> {
    for s in symbol_then_bracket(text, at, symbols) {
        let open = at + s.len() + 1;
        for (k, c) in text[open..].char_indices() {
            if c == ':' {
                break;
            }
            if c == ']' {
                return Some(open + k + 1);
            }
        }
    }
    None
}

/// Java's `.`: anything but a line terminator.
fn line_terminator(c: char) -> bool {
    matches!(c, '\n' | '\r' | '\u{85}' | '\u{2028}' | '\u{2029}')
}

/// `(symbols)\[[^\]]*:[^\n\r\u0085  ]*?\]` at `at`: the greedy run backs off to its last colon, and from
/// there the first `]` ends it unless a line terminator comes first.
fn range_at(text: &str, at: usize, symbols: &[String]) -> Option<usize> {
    for s in symbol_then_bracket(text, at, symbols) {
        let open = at + s.len() + 1;
        let body = &text[open..];
        let Some(close) = body.find(']') else {
            continue;
        };
        let Some(colon) = body[..close].rfind(':') else {
            continue;
        };
        if body[colon..close].chars().any(line_terminator) {
            continue;
        }
        return Some(open + close + 1);
    }
    None
}

/// Every match of a pattern over the text, left to right, each search resuming after the last match.
fn matches(text: &str, at: impl Fn(&str, usize) -> Option<usize>) -> Vec<String> {
    let mut found = Vec::new();
    let mut i = 0;
    while i < text.len() {
        if let Some(end) = at(text, i) {
            found.push(text[i..end].to_string());
            i = end;
        } else {
            i += text[i..].chars().next().map_or(1, char::len_utf8);
        }
    }
    found
}

/// CustomExpression.setExpression's substitutions: each `x[...]` with no colon an IndexExpression, then each `x[a:b]`
/// a RangeExpression, x any of `symbols` (tried in their order), each match's text replaced everywhere by its hash.
fn substitute(text: &str, symbols: &[String], doc: &[String], parts: &mut Vec<Part>) -> String {
    let mut out = text.to_string();
    for m in matches(text, |t, i| index_at(t, i, symbols)) {
        let open = m.find('[').unwrap();
        let part = Part::index(&m[open + 1..m.len() - 1], &m[..open], doc);
        out = out.replace(&m, part.hash());
        parts.push(part);
    }
    let indexed = out.clone();
    for m in matches(&indexed, |t, i| range_at(t, i, symbols)) {
        let open = m.find('[').unwrap();
        let close = m.find(']').unwrap();
        let colon = m.find(':').unwrap();
        let part = Part::range(&m[open + 1..colon], &m[colon + 1..close], &m[..open], doc);
        out = out.replace(&m, part.hash());
        parts.push(part);
    }
    out
}

/// One expression of the list, as CustomExpression builds it in the document as it stands.
pub struct Expression {
    pub symbol: String,
    formula: String,
    pub parts: Vec<Part>,
    text: String,
    pub tokens: Option<Vec<Token>>,
}

impl Expression {
    fn new(spec: &ExpressionSpec, doc: &[String]) -> Expression {
        let symbol = java_trim(&spec.symbol).to_string();
        // getAllSymbols leaves its own symbol out.
        let symbols: Vec<String> = doc.iter().filter(|s| **s != symbol).cloned().collect();
        let mut parts = Vec::new();
        let text = substitute(&spec.expression, &symbols, doc, &mut parts);
        Expression {
            symbol,
            formula: spec.expression.clone(),
            parts,
            text,
            tokens: None,
        }
    }

    /// api/Expressions.symbolFault against the document's types.
    fn symbol_fault(&self, doc: &[String]) -> Option<Fault> {
        let symbol = &self.symbol;
        if symbol.is_empty() {
            return Some(Fault::Empty);
        }
        if symbol.chars().any(|c| !is_letter(c) && c != '_') {
            return Some(Fault::Characters);
        }
        let lower = symbol.to_lowercase();
        if EXP4J_FUNCTIONS.contains(&lower.as_str()) || OPERATOR_FUNCTIONS.contains(&lower.as_str())
        {
            return Some(Fault::Function);
        }
        doc.contains(symbol).then_some(Fault::Taken)
    }

    /// api/Expressions.formulaFault: checkExpression, then checkComputes.
    fn formula_fault(&mut self, doc: &[String]) -> Option<Fault> {
        if java_trim(&self.formula).is_empty() {
            return Some(Fault::Empty);
        }
        if self.formula.contains(['{', '}']) {
            return Some(Fault::Characters);
        }
        let ok = self.check(doc)
            && computes(self.tokens.as_deref())
            && self.parts.iter().all(Part::computes);
        (!ok).then_some(Fault::Formula)
    }

    /// checkExpression: balanced brackets, a colon only inside `[]`, none of `# $ =`, and it builds.
    fn check(&mut self, doc: &[String]) -> bool {
        let (mut round, mut square) = (0i64, 0i64);
        for c in self.formula.chars() {
            match c {
                '(' => round += 1,
                ')' => round -= 1,
                '[' => square += 1,
                ']' => square -= 1,
                ':' if square <= 0 => return false,
                '#' | '$' | '=' => return false,
                _ => {}
            }
        }
        if round != 0 || square != 0 {
            return false;
        }
        // Every type of the document is a variable now, its own symbol too when it is taken.
        let mut vars: Vec<&str> = doc.iter().map(String::as_str).collect();
        vars.extend(self.parts.iter().map(Part::hash));
        self.tokens = build(&self.text, &vars);
        self.tokens.is_some()
    }
}

/// The list as api/Expressions reads it: each expression in the document as the ones before left it. Answers each
/// one's faults and the expressions a flight calculates.
pub fn read_list(list: &[ExpressionSpec]) -> (Vec<ExpressionFault>, Vec<Expression>) {
    let mut doc: Vec<String> = EXPRESSION_SYMBOLS.iter().map(|s| s.to_string()).collect();
    let mut faults = Vec::new();
    let mut flown = Vec::new();
    for spec in list {
        let mut e = Expression::new(spec, &doc);
        let symbol = e.symbol_fault(&doc);
        let expression = e.formula_fault(&doc);
        faults.push(ExpressionFault { symbol, expression });
        if symbol.is_some() {
            continue;
        }
        doc.push(e.symbol.clone());
        if expression.is_none() {
            flown.push(e);
        }
    }
    (faults, flown)
}

/// api/Expressions.faultsJson's faults: what is wrong with each symbol and formula, in list order.
pub fn check_expressions(list: &[ExpressionSpec]) -> Vec<ExpressionFault> {
    read_list(list).0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(symbol: &str, expression: &str) -> ExpressionSpec {
        ExpressionSpec {
            symbol: symbol.into(),
            expression: expression.into(),
        }
    }

    #[test]
    fn hash_matches_java() {
        // "2.5" hashes to 49529 and "h" to 104: 49633, each digit shifted 17 to a letter.
        assert_eq!(hash_of("2.5", "h"), "$EJGDD");
    }

    #[test]
    fn faults() {
        let f = check_expressions(&[
            spec("", "1"),
            spec("a1", "1"),
            spec("sin", "1"),
            spec("h", "1"),
            spec("x", ""),
            spec("y", "{1}"),
            spec("z", "h[1:2]+Vz[t-1]"),
            spec("w", "z+1"),
            spec("v", "h:2"),
        ]);
        let codes: Vec<(Option<&str>, Option<&str>)> = f
            .iter()
            .map(|f| (f.symbol.map(Fault::code), f.expression.map(Fault::code)))
            .collect();
        assert_eq!(
            codes,
            vec![
                (Some("empty"), None),
                (Some("characters"), None),
                (Some("function"), None),
                (Some("taken"), None),
                (None, Some("empty")),
                (None, Some("characters")),
                (None, None),
                (None, None),
                (None, Some("formula")),
            ]
        );
    }
}
