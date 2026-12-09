//! A custom expression's formula as OpenRocket reads it (CustomExpression's ExpressionBuilder, the exp4j OpenRocket
//! carries): the text with each unary sign marked, its tokens, and the postfix order the operator stack gives them.
//! OpenRocket's quirks are kept, since a formula OpenRocket accepts must be accepted and one it refuses refused:
//!
//! - Whitespace goes before anything is read, so `1 2` is the number 12. A `+` or `-` first in the formula or right
//!   after `(` or another operator is a sign: `+` is dropped and `-` negates.
//! - Precedence: `+ -` 1, `* / %` 2, `^` 3 (right to left), a negating `-` 4 (right to left).
//! - `( [ {` all open and `) ] }` all close, any one any other.
//! - A built-in function leaves the operator stack at the next operator; OpenRocket's own (mean, lclip and the rest)
//!   do not, so they apply to everything up to their closing bracket.
//! - Any check that throws in Java is a FormulaError here, or a formula that does not compute.
//!
//! Characters are Java's UTF-16 units: a character outside the Basic Multilingual Plane is two surrogates, neither a
//! letter, a digit nor whitespace.
use super::java_chars::{DIGITS, LETTERS, within};
use crate::layout::{
    CUSTOM_BINF, CUSTOM_LCLIP, CUSTOM_MAX, CUSTOM_MEAN, CUSTOM_MIN, CUSTOM_RMS, CUSTOM_STDEV,
    CUSTOM_TNEAR, CUSTOM_TRAPZ, CUSTOM_UCLIP, CUSTOM_VAR, FUNCTION_ABS, FUNCTION_ACOS,
    FUNCTION_ASIN, FUNCTION_ATAN, FUNCTION_CBRT, FUNCTION_CEIL, FUNCTION_COS, FUNCTION_COSH,
    FUNCTION_EXP, FUNCTION_EXPM1, FUNCTION_FLOOR, FUNCTION_LOG, FUNCTION_LOG10, FUNCTION_RANDOM,
    FUNCTION_ROUND, FUNCTION_SIN, FUNCTION_SINH, FUNCTION_SQRT, FUNCTION_TAN, FUNCTION_TANH,
    OP_ADD, OP_DIVIDE, OP_MODULO, OP_MULTIPLY, OP_NEGATE, OP_POWER, OP_SUBTRACT,
};

/// Why a formula does not build: whatever Java throws there.
#[derive(Clone, Debug, PartialEq)]
pub struct FormulaError(pub String);

fn empty_stack() -> FormulaError {
    FormulaError("empty stack".to_string())
}

/// FunctionToken's functions, by the upper-case name a formula may write in any case, and the kernel's code for each.
const FUNCTIONS: [(&str, u32); 20] = [
    ("ABS", FUNCTION_ABS),
    ("ACOS", FUNCTION_ACOS),
    ("ASIN", FUNCTION_ASIN),
    ("ATAN", FUNCTION_ATAN),
    ("CBRT", FUNCTION_CBRT),
    ("CEIL", FUNCTION_CEIL),
    ("COS", FUNCTION_COS),
    ("COSH", FUNCTION_COSH),
    ("EXP", FUNCTION_EXP),
    ("EXPM1", FUNCTION_EXPM1),
    ("FLOOR", FUNCTION_FLOOR),
    ("ROUND", FUNCTION_ROUND),
    ("RANDOM", FUNCTION_RANDOM),
    ("LOG", FUNCTION_LOG),
    ("SIN", FUNCTION_SIN),
    ("SINH", FUNCTION_SINH),
    ("SQRT", FUNCTION_SQRT),
    ("TAN", FUNCTION_TAN),
    ("TANH", FUNCTION_TANH),
    ("LOG10", FUNCTION_LOG10),
];

/// Functions.getAllFunction: OpenRocket's own, named exactly, how many arguments each takes, and the kernel's code.
const CUSTOM_FUNCTIONS: [(&str, u32, u32); 11] = [
    ("mean", 1, CUSTOM_MEAN),
    ("min", 1, CUSTOM_MIN),
    ("max", 1, CUSTOM_MAX),
    ("var", 1, CUSTOM_VAR),
    ("stdev", 1, CUSTOM_STDEV),
    ("rms", 1, CUSTOM_RMS),
    ("lclip", 2, CUSTOM_LCLIP),
    ("uclip", 2, CUSTOM_UCLIP),
    ("binf", 3, CUSTOM_BINF),
    ("trapz", 1, CUSTOM_TRAPZ),
    ("tnear", 2, CUSTOM_TNEAR),
];

/// Tokenizer's names that no variable may take, compared in lower case: FunctionToken's less round, random, log10.
const RESERVED_NAMES: [&str; 17] = [
    "abs", "acos", "asin", "atan", "cbrt", "ceil", "cos", "cosh", "exp", "expm1", "floor", "log",
    "sin", "sinh", "sqrt", "tan", "tanh",
];

/// OperatorToken's operations by the kernel's code.
pub fn operator_code(op: char) -> u32 {
    match op {
        '+' => OP_ADD,
        '-' => OP_SUBTRACT,
        '*' => OP_MULTIPLY,
        '/' => OP_DIVIDE,
        '%' => OP_MODULO,
        '^' => OP_POWER,
        _ => OP_NEGATE,
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Token {
    Number(f64),
    Variable(String),
    /// A built-in function by its kernel code (FUNCTION_*).
    Function(u32),
    /// One of OpenRocket's functions: its argument count and kernel code (CUSTOM_*).
    Custom {
        argc: usize,
        code: u32,
    },
    /// One of `+ - * / % ^`, or `#` for a negating `-`.
    Operator(char),
    Bracket {
        open: bool,
    },
    Separator,
}

/// A character Java sees as one UTF-16 unit; a supplementary one is two surrogates and none of the classes below.
fn bmp(c: char) -> bool {
    (c as u32) <= 0xffff
}

/// Character.isLetter on one UTF-16 unit.
pub fn is_letter(c: char) -> bool {
    within(&LETTERS, c)
}

/// Character.isDigit on one UTF-16 unit.
pub fn is_digit(c: char) -> bool {
    within(&DIGITS, c)
}

/// Character.isWhitespace: the Unicode space, line and paragraph separators but the no-break spaces, and the ASCII
/// controls Java names (tab to carriage return, 0x1c to 0x1f).
pub fn is_whitespace(c: char) -> bool {
    let u = c as u32;
    matches!(u, 0x09..=0x0d | 0x1c..=0x20 | 0x1680 | 0x2000..=0x2006 | 0x2008..=0x200a | 0x2028 | 0x2029 | 0x205f
        | 0x3000)
}

fn is_operator(c: char) -> bool {
    matches!(c, '+' | '-' | '*' | '/' | '%' | '^' | '#')
}

/// Java's String.trim: the characters at or below a space, from both ends.
pub fn java_trim(s: &str) -> &str {
    s.trim_matches(|c: char| (c as u32) <= 0x20)
}

/// Java's Character.toUpperCase and toLowerCase on one unit: a character whose case is more than one character keeps
/// itself.
fn upper(c: char) -> char {
    let mut it = c.to_uppercase();
    match (it.next(), it.next()) {
        (Some(u), None) if bmp(u) => u,
        _ => c,
    }
}

fn lower(c: char) -> char {
    let mut it = c.to_lowercase();
    match (it.next(), it.next()) {
        (Some(l), None) if bmp(l) => l,
        _ => c,
    }
}

/// Java's String.equalsIgnoreCase, one UTF-16 unit at a time.
pub fn java_equals_ignore_case(a: &str, b: &str) -> bool {
    if a.encode_utf16().count() != b.encode_utf16().count() {
        return false;
    }
    if a.chars().count() != b.chars().count() {
        // Same UTF-16 length, different surrogate pairs against plain units: a surrogate matches only itself.
        return false;
    }
    a.chars().zip(b.chars()).all(|(x, y)| {
        if x == y {
            return true;
        }
        if !bmp(x) || !bmp(y) {
            return false;
        }
        let (ux, uy) = (upper(x), upper(y));
        ux == uy || lower(ux) == lower(uy)
    })
}

/// InfixTranslator.substituteUnaryOperators: whitespace out, a `+` sign dropped, a `-` sign marked `#`.
fn mark_signs(text: &str) -> Vec<char> {
    let mut out: Vec<char> = Vec::new();
    for (i, c) in text.chars().enumerate() {
        let last = out.last().copied().unwrap_or(' ');
        let binary = i > 0 && last != '(' && !is_operator(last);
        if c == '+' {
            if binary {
                out.push(c);
            }
        } else if c == '-' {
            out.push(if binary { '-' } else { '#' });
        } else if !is_whitespace(c) {
            out.push(c);
        }
    }
    out
}

/// Double.parseDouble on a run of digits and points: ASCII digits with at most one point, and at least one digit.
fn parse_number(text: &str) -> Result<f64, FormulaError> {
    let bad = || FormulaError(format!("For input string: \"{text}\""));
    let points = text.chars().filter(|&c| c == '.').count();
    let digits = text.chars().filter(|c| c.is_ascii_digit()).count();
    if points > 1 || digits == 0 || points + digits != text.chars().count() {
        return Err(bad());
    }
    text.parse::<f64>().map_err(|_| bad())
}

/// The UTF-16 index of the character at `i`, as Java reports a position.
fn utf16_index(text: &[char], i: usize) -> usize {
    text[..i].iter().map(|c| c.len_utf16()).sum()
}

fn unparsable(text: &[char], i: usize) -> FormulaError {
    let c = text[i];
    // Java names the unit at the position: the high surrogate of a supplementary character, which prints as '?'.
    let shown = if bmp(c) { c } else { '?' };
    FormulaError(format!(
        "Unable to parse character at position {}: '{}'",
        utf16_index(text, i),
        shown
    ))
}

/// Tokenizer.tokenize over the marked text: each name a variable, then a function, then one of OpenRocket's own.
fn tokenize(text: &[char], variables: &[&str]) -> Result<Vec<Token>, FormulaError> {
    let mut tokens = Vec::new();
    let mut i = 0;
    while i < text.len() {
        let c = text[i];
        if c == ' ' {
            i += 1;
            continue;
        }
        if is_digit(c) || c == '.' {
            let mut end = i + 1;
            while end < text.len() && (is_digit(text[end]) || text[end] == '.') {
                end += 1;
            }
            let s: String = text[i..end].iter().collect();
            tokens.push(Token::Number(parse_number(&s)?));
            i = end;
        } else if is_letter(c) || c == '_' || c == '$' {
            let mut end = i + 1;
            while end < text.len() {
                let d = text[end];
                if !(is_letter(d) || is_digit(d) || d == '_' || d == '$') {
                    break;
                }
                end += 1;
            }
            let name: String = text[i..end].iter().collect();
            let up = name.to_uppercase();
            if variables.contains(&name.as_str()) {
                tokens.push(Token::Variable(name));
            } else if let Some(&(_, code)) = FUNCTIONS.iter().find(|(n, _)| *n == up) {
                tokens.push(Token::Function(code));
            } else if let Some(&(_, argc, code)) =
                CUSTOM_FUNCTIONS.iter().find(|(n, _, _)| *n == name)
            {
                tokens.push(Token::Custom {
                    argc: argc as usize,
                    code,
                });
            } else {
                return Err(unparsable(text, i));
            }
            i = end;
        } else {
            tokens.push(match c {
                ',' => Token::Separator,
                '(' | '[' | '{' => Token::Bracket { open: true },
                ')' | ']' | '}' => Token::Bracket { open: false },
                _ if is_operator(c) => Token::Operator(c),
                _ => return Err(unparsable(text, i)),
            });
            i += 1;
        }
    }
    Ok(tokens)
}

/// OperatorToken.Operation's precedence and whether it groups left to right.
fn precedence(op: char) -> (u32, bool) {
    match op {
        '+' | '-' => (1, true),
        '*' | '/' | '%' => (2, true),
        '^' => (3, false),
        _ => (4, false),
    }
}

/// Each token's mutateStackForInfixTranslation in turn, then the stack emptied onto the output.
fn postfix(tokens: Vec<Token>) -> Result<Vec<Token>, FormulaError> {
    let mut out = Vec::new();
    let mut stack: Vec<Token> = Vec::new();
    for token in tokens {
        match token {
            Token::Number(_) | Token::Variable(_) => out.push(token),
            Token::Function(_) | Token::Custom { .. } => stack.push(token),
            Token::Operator(op) => {
                let (p, left) = precedence(op);
                while let Some(t) = stack.last() {
                    match t {
                        Token::Function(_) => out.push(stack.pop().unwrap()),
                        Token::Operator(before) => {
                            let b = precedence(*before).0;
                            if if left { p <= b } else { p < b } {
                                out.push(stack.pop().unwrap());
                            } else {
                                break;
                            }
                        }
                        _ => break,
                    }
                }
                stack.push(token);
            }
            Token::Bracket { open: true } => stack.push(token),
            Token::Bracket { open: false } => {
                while let Token::Operator(_)
                | Token::Function(_)
                | Token::Custom { .. }
                | Token::Bracket { open: false } = stack.last().ok_or_else(empty_stack)?
                {
                    out.push(stack.pop().unwrap());
                }
                stack.pop();
            }
            Token::Separator => {
                while !matches!(stack.last().ok_or_else(empty_stack)?, Token::Bracket { .. }) {
                    out.push(stack.pop().unwrap());
                }
            }
        }
    }
    while let Some(t) = stack.pop() {
        out.push(t);
    }
    Ok(out)
}

/// ExpressionBuilder.build with these variables: the postfix order of the formula, or a FormulaError where Java
/// throws. A variable may not be named as a function.
pub fn build_formula(text: &str, variables: &[&str]) -> Result<Vec<Token>, FormulaError> {
    let mut names: Vec<&str> = Vec::new();
    for &v in variables {
        if !names.contains(&v) {
            names.push(v);
        }
    }
    let tokens = postfix(tokenize(&mark_signs(text), &names)?)?;
    for name in names {
        if RESERVED_NAMES.contains(&name.to_lowercase().as_str()) {
            return Err(FormulaError(format!(
                "Variable '{name}' can not have the same name as a function"
            )));
        }
        for (f, _, _) in CUSTOM_FUNCTIONS {
            if java_equals_ignore_case(f, name) {
                return Err(FormulaError(format!(
                    "variable '{name}' cannot have the same name as a custom function {f}"
                )));
            }
        }
    }
    Ok(tokens)
}

/// ExpressionCache.computes: PostfixExpression.calculate with every variable unknown does not throw. Only the stack's
/// shape can throw then: an operator or function short of operands, a bracket or separator left in the postfix order,
/// or nothing left to return.
pub fn computes(tokens: Option<&[Token]>) -> bool {
    let Some(tokens) = tokens else {
        return false;
    };
    let mut depth = 0usize;
    for t in tokens {
        let pops = match t {
            Token::Number(_) | Token::Variable(_) => 0,
            Token::Function(_) => 1,
            Token::Custom { argc, .. } => *argc,
            Token::Operator(op) => {
                if *op == '#' {
                    1
                } else {
                    2
                }
            }
            _ => return false,
        };
        if depth < pops {
            return false;
        }
        depth = depth - pops + 1;
    }
    depth > 0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn post(text: &str, vars: &[&str]) -> Vec<Token> {
        build_formula(text, vars).unwrap()
    }

    #[test]
    fn signs_and_precedence() {
        // -2^2: the negation binds tighter than the power.
        assert_eq!(
            post("-2^2", &[]),
            vec![
                Token::Number(2.0),
                Token::Operator('#'),
                Token::Number(2.0),
                Token::Operator('^')
            ]
        );
        assert_eq!(post("1 2", &[]), vec![Token::Number(12.0)]);
        assert!(computes(Some(&post("lclip(h,5)+1", &["h"]))));
        assert!(!computes(Some(&post(" -1", &[]))));
    }

    /// The postfix order as text: numbers, names, functions in lower case, `#` for a sign.
    fn postfix(text: &str) -> String {
        let word = |t: &Token| match t {
            Token::Number(v) => {
                if v.fract() == 0.0 {
                    format!("{v:.0}")
                } else {
                    v.to_string()
                }
            }
            Token::Variable(name) => name.clone(),
            Token::Function(code) => FUNCTIONS
                .iter()
                .find(|(_, c)| c == code)
                .unwrap()
                .0
                .to_lowercase(),
            Token::Custom { argc, code } => {
                let name = CUSTOM_FUNCTIONS
                    .iter()
                    .find(|(_, _, c)| c == code)
                    .unwrap()
                    .0;
                format!("{name}/{argc}")
            }
            Token::Operator(op) => op.to_string(),
            Token::Bracket { open } => (if *open { "(" } else { ")" }).to_string(),
            Token::Separator => ",".to_string(),
        };
        post(text, &["h", "t", "r", "u"])
            .iter()
            .map(word)
            .collect::<Vec<_>>()
            .join(" ")
    }

    #[test]
    fn reads_in_postfix_order() {
        for (formula, order) in [
            ("1+2*3", "1 2 3 * +"),
            ("(1+2)*3", "1 2 + 3 *"),
            ("2^3^2", "2 3 2 ^ ^"),
            // The sign binds before ^: (-2)^2.
            ("-2^2", "2 # 2 ^"),
            ("2^-2", "2 2 # ^"),
            ("-h", "h #"),
            ("+h", "h"),
            ("1--1", "1 1 # -"),
            ("1-+1", "1 1 -"),
            ("h/t/2", "h t / 2 /"),
            ("1 2", "12"),
            ("1.", "1"),
            (".5", "0.5"),
            ("(1)(2)", "1 2"),
            ("([1)]", "1"),
            ("[h]", "h"),
            ("sin(0)+COS(0)", "0 sin 0 cos +"),
            ("lclip(h,5)+1", "h 5 1 + lclip/2"),
            ("(lclip(h,5))+1", "h 5 lclip/2 1 +"),
            ("mean(r)", "r mean/1"),
            ("binf(r,1,4)", "r 1 4 binf/3"),
            ("mean(1,2)", "1 2 mean/1"),
        ] {
            assert_eq!(postfix(formula), order, "{formula}");
            assert!(
                computes(Some(&post(formula, &["h", "t", "r", "u"]))),
                "{formula}"
            );
        }
    }

    #[test]
    fn what_does_not_compute_or_build() {
        let vars = ["h", "t", "r", "u"];
        for formula in [
            "1-", "*1", "()", "1)", ")(", ",1", "sin()", "lclip(h)", "(1",
        ] {
            let tokens = build_formula(formula, &vars).ok();
            assert!(!computes(tokens.as_deref()), "{formula}");
        }
        for formula in ["1.2.3", ".", "x", "h t", "1&2"] {
            assert!(build_formula(formula, &vars).is_err(), "{formula}");
        }
        assert_eq!(post("1", &["round", "log10"]), vec![Token::Number(1.0)]);
    }

    #[test]
    fn refusals() {
        assert!(build_formula("q", &[]).is_err());
        assert!(build_formula("1..2", &[]).is_err());
        assert!(build_formula("h", &["h", "Sin"]).is_err());
        assert!(build_formula("h", &["h", "MEAN"]).is_err());
        assert!(build_formula("sın(1)", &[]).is_ok());
    }
}
