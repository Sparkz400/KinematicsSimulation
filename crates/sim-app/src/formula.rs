//! The user's own formulas over the signals of the scopes: `motor.a.torque * motor.a.speed`, read by a small parser that
//! knows numbers, signals, + - * / ^, brackets and a few functions and nothing else, with the unit of the result worked
//! out and an error named at its place.

use crate::numbers;
use crate::runs::History;
use sim_core::SignalInfo;
use std::collections::BTreeMap;
use std::ops::Range;

/// A formula as the user wrote it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Formula {
    pub name: String,
    pub text: String,
    /// Written with decimal commas (`numbers::set_mark`); else with points.
    pub comma: bool,
}

/// Why a text is no formula: what of it (bytes), and the message with its detail.
#[derive(Debug, Clone, PartialEq)]
pub struct Fault {
    pub at: Range<usize>,
    pub key: &'static str,
    pub detail: String,
}

/// The functions of one value, and those with a second one behind a semicolon.
pub const FUNCTIONS: [&str; 16] = [
    "abs",
    "sqrt",
    "sin",
    "cos",
    "tan",
    "asin",
    "acos",
    "atan",
    "exp",
    "ln",
    "sign",
    "derivative",
    "integral",
    "min",
    "max",
    "mean",
];
/// No formula a person writes is longer, and none can use up the stack.
const LONGEST: usize = 2000;
const DEEPEST: usize = 100;

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Number(f64),
    Name(String),
    Sign(char),
}

/// The formula's parts and where they stand. A comma between digits is a decimal one where `comma` says so; every other
/// one parts a function's values, as a semicolon does.
fn tokens(text: &str, comma: bool) -> Result<Vec<(Range<usize>, Token)>, Fault> {
    let mut found = Vec::new();
    let rest = |i: usize| text[i..].chars().next();
    let digit = |i: usize| rest(i).is_some_and(|c| c.is_ascii_digit());
    let mut i = 0;
    while let Some(c) = rest(i) {
        let start = i;
        i += c.len_utf8();
        if c.is_whitespace() {
            continue;
        }
        let token = if c.is_ascii_digit() || c == '.' && digit(i) {
            while digit(i) || (rest(i) == Some('.') || comma && rest(i) == Some(',')) && digit(i + 1) {
                i += 1;
            }
            if matches!(rest(i), Some('e' | 'E')) {
                let signed = i + 1 + usize::from(matches!(rest(i + 1), Some('+' | '-')));
                if digit(signed) {
                    i = signed;
                    while digit(i) {
                        i += 1;
                    }
                }
            }
            let number = numbers::read(&text[start..i], comma);
            Token::Number(number.ok_or_else(|| fault(start..i, "formula-number", &text[start..i]))?)
        } else if c.is_alphabetic() || c == '_' {
            while let Some(c) = rest(i).filter(|c| c.is_alphanumeric() || matches!(c, '_' | '.')) {
                i += c.len_utf8();
            }
            Token::Name(text[start..i].to_string())
        } else {
            Token::Sign(match c {
                ',' => ';',
                '·' | '×' => '*',
                '\u{2212}' => '-',
                '+' | '-' | '*' | '/' | '^' | '(' | ')' | ';' => c,
                _ => return Err(fault(start..i, "formula-sign", &text[start..i])),
            })
        };
        found.push((start..i, token));
    }
    Ok(found)
}

fn fault(at: Range<usize>, key: &'static str, detail: &str) -> Fault {
    Fault { at, key, detail: detail.to_string() }
}

/// `text` written with decimal commas (`comma`) as the other language writes it; what cannot be read stays as it is.
pub fn respelled(text: &str, comma: bool) -> String {
    let Ok(tokens) = tokens(text, comma) else { return text.to_string() };
    let (mut out, mut end) = (String::new(), 0);
    for (at, token) in tokens {
        out += &text[end..at.start];
        match token {
            Token::Number(v) if comma => out += &v.to_string(),
            Token::Number(v) => out += &v.to_string().replace('.', ","),
            Token::Sign(';') => out.push(';'),
            _ => out += &text[at.clone()],
        }
        end = at.end;
    }
    out + &text[end..]
}

/// A unit as powers of the SI's base units; what is none of them (%, inc, 1/h's h) stands for itself.
#[derive(Debug, Clone, Default, PartialEq)]
struct Unit(BTreeMap<String, f64>);

/// The units with a name of their own, as the base units they are.
const NAMED: [(&str, &[(&str, f64)]); 8] = [
    ("N", &[("kg", 1.0), ("m", 1.0), ("s", -2.0)]),
    ("J", &[("kg", 1.0), ("m", 2.0), ("s", -2.0)]),
    ("W", &[("kg", 1.0), ("m", 2.0), ("s", -3.0)]),
    ("V", &[("kg", 1.0), ("m", 2.0), ("s", -3.0), ("A", -1.0)]),
    ("Pa", &[("kg", 1.0), ("m", -1.0), ("s", -2.0)]),
    ("Ω", &[("kg", 1.0), ("m", 2.0), ("s", -3.0), ("A", -2.0)]),
    ("Hz", &[("s", -1.0)]),
    ("C", &[("A", 1.0), ("s", 1.0)]),
];

impl Unit {
    /// The unit `text` names, as the signals have it: "N m/rad", "m/s2", "1/h".
    fn of(text: &str) -> Self {
        let mut unit = Self::default();
        for (i, part) in text.split('/').enumerate() {
            let side = if i == 0 { 1.0 } else { -1.0 };
            for atom in part.split([' ', '·']).filter(|a| !a.is_empty() && *a != "1") {
                let atom = atom.replace('²', "2").replace('³', "3");
                let name = atom.trim_end_matches(|c: char| c.is_ascii_digit()).trim_end_matches('^');
                let power = atom[name.len()..].trim_start_matches('^').parse().unwrap_or(1.0) * side;
                match NAMED.iter().find(|(n, _)| *n == name) {
                    Some((_, parts)) => parts.iter().for_each(|(base, p)| unit.add(base, p * power)),
                    None => unit.add(name, power),
                }
            }
        }
        unit
    }

    fn add(&mut self, base: &str, power: f64) {
        let now = self.0.entry(base.to_string()).or_default();
        *now += power;
        if now.abs() < 1e-9 {
            self.0.remove(base);
        }
    }

    fn times(&self, other: &Self, power: f64) -> Self {
        let mut unit = self.clone();
        other.0.iter().for_each(|(base, p)| unit.add(base, p * power));
        unit
    }

    /// Without the radian, which is a plain number: a torque times a speed is a power.
    fn plain(&self) -> Self {
        let mut unit = self.clone();
        unit.0.remove("rad");
        unit
    }

    fn is_number(&self) -> bool {
        self.plain().0.is_empty()
    }

    fn text(&self) -> String {
        let named =
            |unit: &Self| NAMED.iter().find(|(_, parts)| Self::from(parts) == *unit).map(|(n, _)| n.to_string());
        // An angular speed is no frequency.
        let plain = self.plain();
        if let Some(name) = named(self).or_else(|| named(&plain).filter(|n| n != "Hz")) {
            return name;
        }
        let side = |above: bool| -> String {
            let atom = |(base, p): (&String, &f64)| match p.abs() {
                1.0 => base.clone(),
                p if p == 2.0 || p == 3.0 => format!("{base}{p}"),
                p => format!("{base}^{p}"),
            };
            self.0.iter().filter(|(_, p)| (**p > 0.0) == above).map(atom).collect::<Vec<_>>().join(" ")
        };
        match (side(true), side(false)) {
            (above, below) if below.is_empty() => above,
            (above, below) if above.is_empty() => format!("1/{below}"),
            (above, below) => format!("{above}/{below}"),
        }
    }

    fn from(parts: &[(&str, f64)]) -> Self {
        Self(parts.iter().map(|(base, p)| (base.to_string(), *p)).collect())
    }
}

/// What a part of the formula has for a unit.
#[derive(Debug, Clone, PartialEq)]
enum Of {
    /// Made of numbers alone, which take the unit of what they are added to; the value.
    Constant(f64),
    /// A signal's or a calculation's, with the text a signal's has.
    Unit(Unit, Option<String>),
}

impl Of {
    fn unit(&self) -> Unit {
        match self {
            Self::Constant(_) => Unit::default(),
            Self::Unit(unit, _) => unit.clone(),
        }
    }

    fn text(&self) -> String {
        match self {
            Self::Constant(_) => String::new(),
            Self::Unit(_, Some(text)) => text.clone(),
            Self::Unit(unit, None) => unit.text(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Node {
    Number(f64),
    Signal(usize),
    Minus(Box<Node>),
    Two(char, Box<[Node; 2]>),
    Call(&'static str, Box<Node>),
    /// The mean over so many seconds, half of them before each sample.
    Mean(Box<Node>, f64),
}

/// A formula that was understood, for the signals it was read with.
#[derive(Debug, Clone, PartialEq)]
pub struct Parsed {
    node: Node,
    pub unit: String,
}

impl Formula {
    /// One to start from: how fast `signal` changes.
    pub fn example(signal: &str) -> String {
        format!("derivative({signal})")
    }

    pub fn parse(&self, signals: &[SignalInfo]) -> Result<Parsed, Fault> {
        let end = self.text.len();
        if end > LONGEST {
            return Err(fault(0..end, "formula-long", &LONGEST.to_string()));
        }
        let mut parser = Parser { tokens: tokens(&self.text, self.comma)?, next: 0, end, depth: 0, signals };
        let (node, of) = parser.sum()?;
        match parser.tokens.get(parser.next) {
            Some((at, _)) => Err(fault(at.clone(), "formula-rest", &self.text[at.clone()])),
            None => Ok(Parsed { node, unit: of.text() }),
        }
    }
}

struct Parser<'a> {
    tokens: Vec<(Range<usize>, Token)>,
    next: usize,
    end: usize,
    depth: usize,
    signals: &'a [SignalInfo],
}

type Read = Result<(Node, Of), Fault>;

impl Parser<'_> {
    /// The next sign where it is one of `signs`, taken.
    fn sign(&mut self, signs: &str) -> Option<(char, Range<usize>)> {
        match self.tokens.get(self.next) {
            Some((at, Token::Sign(c))) if signs.contains(*c) => {
                self.next += 1;
                Some((*c, at.clone()))
            }
            _ => None,
        }
    }

    /// Where the next part stands: at the end an empty place behind the text.
    fn here(&self) -> Range<usize> {
        self.tokens.get(self.next).map_or(self.end..self.end, |(at, _)| at.clone())
    }

    fn sum(&mut self) -> Read {
        self.depth += 1;
        if self.depth > DEEPEST {
            return Err(fault(self.here(), "formula-deep", ""));
        }
        let mut left = self.product()?;
        while let Some((c, at)) = self.sign("+-") {
            let right = self.product()?;
            let of = same_unit(&left.1, &right.1, at, |a, b| if c == '+' { a + b } else { a - b })?;
            left = (Node::Two(c, Box::new([left.0, right.0])), of);
        }
        self.depth -= 1;
        Ok(left)
    }

    fn product(&mut self) -> Read {
        let mut left = self.power()?;
        while let Some((c, _)) = self.sign("*/") {
            let right = self.power()?;
            let of = match (&left.1, &right.1) {
                (Of::Constant(a), Of::Constant(b)) => Of::Constant(if c == '*' { a * b } else { a / b }),
                // A number leaves the unit, and the way it is written.
                (of @ Of::Unit(..), Of::Constant(_)) => of.clone(),
                (Of::Constant(_), of @ Of::Unit(..)) if c == '*' => of.clone(),
                (a, b) => Of::Unit(a.unit().times(&b.unit(), if c == '*' { 1.0 } else { -1.0 }), None),
            };
            left = (Node::Two(c, Box::new([left.0, right.0])), of);
        }
        Ok(left)
    }

    /// A sign before a value, weaker than a power: -x^2 is -(x^2).
    fn power(&mut self) -> Read {
        self.depth += 1;
        if self.depth > DEEPEST {
            return Err(fault(self.here(), "formula-deep", ""));
        }
        let signed = self.sign("+-");
        let read = if let Some((c, _)) = signed {
            let (node, of) = self.power()?;
            match (c, of) {
                ('+', of) => (node, of),
                (_, Of::Constant(v)) => (Node::Minus(Box::new(node)), Of::Constant(-v)),
                (_, of) => (Node::Minus(Box::new(node)), of),
            }
        } else {
            let (base, of) = self.value()?;
            match self.sign("^") {
                None => (base, of),
                Some((_, at)) => {
                    let (exponent, by) = self.power()?;
                    let of = match (&of, &by) {
                        (Of::Constant(a), Of::Constant(b)) => Of::Constant(a.powf(*b)),
                        (of, Of::Constant(b)) => Of::Unit(Unit::default().times(&of.unit(), *b), None),
                        (of, by) if of.unit().is_number() && by.unit().is_number() => Of::Unit(Unit::default(), None),
                        _ => return Err(fault(at, "formula-power", "")),
                    };
                    (Node::Two('^', Box::new([base, exponent])), of)
                }
            }
        };
        self.depth -= 1;
        Ok(read)
    }

    fn value(&mut self) -> Read {
        let at = self.here();
        let Some((_, token)) = self.tokens.get(self.next).cloned() else {
            return Err(fault(at, "formula-ends", ""));
        };
        self.next += 1;
        match token {
            Token::Number(v) => Ok((Node::Number(v), Of::Constant(v))),
            Token::Sign('(') => {
                let inner = self.sum()?;
                self.close(at)?;
                Ok(inner)
            }
            Token::Sign(c) => Err(fault(at, "formula-value", &c.to_string())),
            Token::Name(name) => {
                if let Some((_, open)) = self.sign("(") {
                    return self.call(&name, at, open);
                }
                if name == "pi" {
                    return Ok((Node::Number(std::f64::consts::PI), Of::Constant(std::f64::consts::PI)));
                }
                if FUNCTIONS.contains(&name.as_str()) {
                    return Err(fault(at, "formula-brackets", &name));
                }
                let i = self.signals.iter().position(|s| s.id == name);
                let i = i.ok_or_else(|| fault(at, "formula-signal", &name))?;
                let unit = &self.signals[i].unit;
                Ok((Node::Signal(i), Of::Unit(Unit::of(unit), Some(unit.clone()))))
            }
        }
    }

    fn close(&mut self, open: Range<usize>) -> Result<(), Fault> {
        match (self.sign(")"), self.tokens.get(self.next)) {
            (Some(_), _) => Ok(()),
            (None, Some((at, Token::Sign(';')))) => Err(fault(at.clone(), "formula-one-value", "")),
            (None, Some((at, _))) => Err(fault(at.clone(), "formula-operator", "")),
            (None, None) => Err(fault(open, "formula-open", "")),
        }
    }

    fn call(&mut self, name: &str, at: Range<usize>, open: Range<usize>) -> Read {
        let Some(name) = FUNCTIONS.into_iter().find(|f| *f == name) else {
            return Err(fault(at, "formula-function", name));
        };
        let (node, of) = self.sum()?;
        let two = matches!(name, "min" | "max" | "mean");
        if two {
            let between = self.here();
            if self.sign(";").is_none() {
                return Err(fault(between, "formula-two-values", name));
            }
        }
        let second_at = self.here();
        let second = if two { Some(self.sum()?) } else { None };
        self.close(open)?;
        let seconds = Unit::of("s");
        let number = |f: fn(f64) -> f64| match &of {
            Of::Constant(v) => Of::Constant(f(*v)),
            _ => Of::Unit(Unit::default(), None),
        };
        let of = match (name, second) {
            ("mean", Some((_, Of::Constant(over)))) if over > 0.0 && over.is_finite() => {
                return Ok((Node::Mean(Box::new(node), over), of));
            }
            ("mean", _) => return Err(fault(second_at, "formula-mean", "")),
            (_, Some((second, by))) => {
                let of = same_unit(&of, &by, at, if name == "min" { f64::min } else { f64::max })?;
                let sign = if name == "min" { '<' } else { '>' };
                return Ok((Node::Two(sign, Box::new([node, second])), of));
            }
            ("abs", None) => match of {
                Of::Constant(v) => Of::Constant(v.abs()),
                of => of,
            },
            ("sqrt", None) => match of {
                Of::Constant(v) => Of::Constant(v.sqrt()),
                of => Of::Unit(Unit::default().times(&of.unit(), 0.5), None),
            },
            ("derivative", None) => Of::Unit(of.unit().times(&seconds, -1.0), None),
            ("integral", None) => Of::Unit(of.unit().times(&seconds, 1.0), None),
            ("sign", None) => number(sign),
            _ if !of.unit().is_number() => return Err(fault(at, "formula-plain", &of.text())),
            _ => number(function(name)),
        };
        Ok((Node::Call(name, Box::new(node)), of))
    }
}

/// The unit of a sum, which its two sides must share.
fn same_unit(a: &Of, b: &Of, at: Range<usize>, of: impl Fn(f64, f64) -> f64) -> Result<Of, Fault> {
    match (a, b) {
        (Of::Constant(a), Of::Constant(b)) => Ok(Of::Constant(of(*a, *b))),
        (unit, Of::Constant(_)) | (Of::Constant(_), unit) => Ok(unit.clone()),
        (a, b) if a.unit().plain() == b.unit().plain() => Ok(a.clone()),
        (a, b) => Err(fault(at, "formula-units", &format!("[{}], [{}]", a.text(), b.text()))),
    }
}

fn sign(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v.signum() }
}

fn function(name: &str) -> fn(f64) -> f64 {
    match name {
        "abs" => f64::abs,
        "sqrt" => f64::sqrt,
        "sin" => f64::sin,
        "cos" => f64::cos,
        "tan" => f64::tan,
        "asin" => f64::asin,
        "acos" => f64::acos,
        "atan" => f64::atan,
        "exp" => f64::exp,
        "ln" => f64::ln,
        _ => sign,
    }
}

impl Parsed {
    /// Its value at each of `rows`, whose first column is the time; no number where there is none (a root of less than
    /// nothing).
    pub fn over(&self, rows: &History) -> Vec<f64> {
        let times: Vec<f64> = rows.iter().map(|row| row[0]).collect();
        self.node.over(rows, &times)
    }
}

impl Node {
    fn over(&self, rows: &History, times: &[f64]) -> Vec<f64> {
        match self {
            Self::Number(v) => vec![*v; times.len()],
            Self::Signal(i) => rows.iter().map(|row| row.get(*i).copied().unwrap_or(f64::NAN)).collect(),
            Self::Minus(node) => each(node.over(rows, times), |v| -v),
            Self::Two(sign, sides) => {
                let of: fn(f64, f64) -> f64 = match sign {
                    '+' => |a, b| a + b,
                    '-' => |a, b| a - b,
                    '*' => |a, b| a * b,
                    '/' => |a, b| a / b,
                    '<' => f64::min,
                    '>' => f64::max,
                    _ => f64::powf,
                };
                let (mut a, b) = (sides[0].over(rows, times), sides[1].over(rows, times));
                a.iter_mut().zip(b).for_each(|(a, b)| *a = of(*a, b));
                a
            }
            Self::Call("derivative", node) => derivative(times, &node.over(rows, times)),
            Self::Call("integral", node) => integral(times, &node.over(rows, times)),
            Self::Call(name, node) => each(node.over(rows, times), function(name)),
            Self::Mean(node, over) => mean(times, &node.over(rows, times), *over),
        }
    }
}

fn each(mut values: Vec<f64>, of: impl Fn(f64) -> f64) -> Vec<f64> {
    values.iter_mut().for_each(|v| *v = of(*v));
    values
}

/// Per sample the slope from the one before to the one after it.
fn derivative(times: &[f64], values: &[f64]) -> Vec<f64> {
    let last = values.len().saturating_sub(1);
    let slope = |i: usize| {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(last));
        (values[b] - values[a]) / (times[b] - times[a])
    };
    (0..values.len()).map(slope).collect()
}

/// The area under the values from the first sample on.
fn integral(times: &[f64], values: &[f64]) -> Vec<f64> {
    let mut sum = 0.0;
    let area = |i: usize| {
        if i > 0 {
            let part = (values[i] + values[i - 1]) / 2.0 * (times[i] - times[i - 1]);
            // A sample without a value leaves a gap and not the rest without one.
            sum += if part.is_finite() { part } else { 0.0 };
        }
        sum
    };
    (0..values.len()).map(area).collect()
}

/// Per sample the mean of those within half of `over` seconds of it.
fn mean(times: &[f64], values: &[f64], over: f64) -> Vec<f64> {
    let half = over / 2.0 * (1.0 + 1e-9);
    let (mut from, mut to) = (0, 0);
    // Summed anew from time to time, so that what rounding leaves does not add up.
    let (mut sum, mut count) = (0.0, 0usize);
    let value = |i: usize| Some(values[i]).filter(|v| v.is_finite());
    (0..values.len())
        .map(|i| {
            while to < values.len() && times[to] <= times[i] + half {
                value(to).into_iter().for_each(|v| (sum, count) = (sum + v, count + 1));
                to += 1;
            }
            while times[from] < times[i] - half {
                value(from).into_iter().for_each(|v| (sum, count) = (sum - v, count - 1));
                from += 1;
            }
            if i % 4096 == 0 {
                sum = (from..to).filter_map(value).sum();
            }
            if count == 0 { f64::NAN } else { sum / count as f64 }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn signals() -> Vec<SignalInfo> {
        let of = |id: &str, unit: &str| SignalInfo::new(id, "", "", unit);
        vec![
            of("time", "s"),
            of("motor.a.torque", "N m"),
            of("motor.a.speed", "rad/s"),
            of("axis.x.position", "m"),
            of("load", "%"),
        ]
    }

    fn read(text: &str, comma: bool) -> Result<Parsed, Fault> {
        Formula { name: String::new(), text: text.into(), comma }.parse(&signals())
    }

    /// One second at 1 kHz: the torque t, the speed 2, the position t^2, the load 50.
    fn rows() -> History {
        let mut rows = History::new(2000);
        for i in 0..=1000 {
            let t = f64::from(i) / 1000.0;
            rows.push(&[t, t, 2.0, t * t, 50.0]);
        }
        rows
    }

    #[test]
    fn a_formula_is_worked_out_as_mathematics_has_it() {
        let rows = rows();
        let at_end = |text: &str, comma: bool| *read(text, comma).unwrap().over(&rows).last().unwrap();
        for (text, value) in [
            ("1 + 2 * 3", 7.0),
            ("-2^2", -4.0),
            ("2^-1", 0.5),
            ("2^3^2", 512.0),
            ("10 - 4 - 3", 3.0),
            ("12 / 2 / 3", 2.0),
            ("(1 + 2) · 3", 9.0),
            ("1.5e3", 1500.0),
            ("max(1; 2) + min(3, 4)", 5.0),
            ("sqrt(16) + abs(-3) + sign(-2)", 6.0),
            ("sin(pi / 2) + cos(0) + ln(exp(2))", 4.0),
            ("motor.a.torque * motor.a.speed", 2.0),
            ("integral(motor.a.torque)", 0.5),
            ("integral(motor.a.torque * motor.a.speed)", 1.0),
        ] {
            assert!((at_end(text, false) - value).abs() < 1e-9, "{text} = {}", at_end(text, false));
        }
        assert_eq!(at_end("1,5 * 2", true), 3.0);
        assert_eq!(at_end("max(1,5; 0,5) + max(2, 1)", true), 3.5);
        // The slope of t^2 at 0.5 s, and its mean over 0.2 s about there: 0.25 + 0.1^2 / 3 with the samples' own share.
        let slope = read("derivative(axis.x.position)", false).unwrap().over(&rows);
        assert!((slope[500] - 1.0).abs() < 1e-9 && (slope[0] - 0.001).abs() < 1e-12, "{} {}", slope[500], slope[0]);
        let mean = read("mean(axis.x.position; 0.2)", false).unwrap().over(&rows);
        let exact = (400..=600).map(|i| (f64::from(i) / 1000.0).powi(2)).sum::<f64>() / 201.0;
        assert!((mean[500] - exact).abs() < 1e-12, "{} for {exact}", mean[500]);
        // Where there is no value there is none; an integral goes on over the gap.
        let root = read("sqrt(motor.a.torque - 0.5)", false).unwrap().over(&rows);
        assert!(root[0].is_nan() && root[1000].is_finite());
        assert!(at_end("integral(sqrt(motor.a.torque - 0.5))", false) > 0.2);
        assert!(read("derivative(time)", false).unwrap().over(&History::new(4)).is_empty());
    }

    #[test]
    fn the_unit_comes_with_it() {
        for (text, unit) in [
            ("motor.a.torque", "N m"),
            ("2 * motor.a.torque + 1", "N m"),
            ("motor.a.torque * motor.a.speed", "W"),
            ("integral(motor.a.torque * motor.a.speed)", "J"),
            ("derivative(axis.x.position)", "m/s"),
            ("derivative(derivative(axis.x.position))", "m/s2"),
            ("derivative(motor.a.speed)", "rad/s2"),
            ("integral(motor.a.speed)", "rad"),
            ("axis.x.position / axis.x.position", ""),
            ("sqrt(axis.x.position^2)", "m"),
            ("1 / time", "Hz"),
            ("load / 100", "%"),
            ("sin(integral(motor.a.speed))", ""),
            ("mean(motor.a.torque; 0.1)", "N m"),
            ("7", ""),
        ] {
            assert_eq!(read(text, false).map(|p| p.unit).as_deref(), Ok(unit), "{text}");
        }
    }

    #[test]
    fn an_error_is_named_at_its_place() {
        for (text, at, key) in [
            ("", 0..0, "formula-ends"),
            ("1 +", 3..3, "formula-ends"),
            ("1 + * 2", 4..5, "formula-value"),
            ("(1 + 2", 0..1, "formula-open"),
            ("1 + 2)", 5..6, "formula-rest"),
            ("2 motor.a.torque", 2..16, "formula-rest"),
            ("(2 3)", 3..4, "formula-operator"),
            ("motor.b.torque", 0..14, "formula-signal"),
            ("1 + foo(2)", 4..7, "formula-function"),
            ("sin", 0..3, "formula-brackets"),
            ("max(1)", 5..6, "formula-two-values"),
            ("abs(1; 2)", 5..6, "formula-one-value"),
            ("mean(load; time)", 11..15, "formula-mean"),
            ("mean(load; 0)", 11..12, "formula-mean"),
            ("motor.a.torque + axis.x.position", 15..16, "formula-units"),
            ("sin(axis.x.position)", 0..3, "formula-plain"),
            ("2 ^ load", 2..3, "formula-power"),
            ("1 $ 2", 2..3, "formula-sign"),
            ("ä + 1", 0..2, "formula-signal"),
            ("1.2.3", 0..5, "formula-number"),
        ] {
            let fault = read(text, false).expect_err(text);
            assert_eq!((fault.at, fault.key), (at, key), "{text}");
        }
        // What could be two numbers is refused here as in every field.
        assert_eq!(read("1.234 * load", true).expect_err("two numbers").key, "formula-number");
        assert_eq!(read("max(1,5)", true).expect_err("one number").key, "formula-two-values");
        for deep in ["(".repeat(900) + "1", "-".repeat(1500) + "1", "2^".repeat(900) + "1"] {
            assert_eq!(read(&deep, false).expect_err("too deep").key, "formula-deep");
        }
        assert_eq!(read(&"1+".repeat(2000), false).expect_err("too long").key, "formula-long");
        assert_eq!(read(&("1+".repeat(900) + "1"), false).unwrap().over(&rows())[0], 901.0);
    }

    #[test]
    fn a_formula_is_respelled_for_the_other_language() {
        assert_eq!(respelled("max(1.5, 2)*axis.1.x", false), "max(1,5; 2)*axis.1.x");
        assert_eq!(respelled("max(1,5; 2)*axis.1.x", true), "max(1.5; 2)*axis.1.x");
        assert_eq!(respelled("1.234", true), "1.234");
    }

    #[test]
    fn every_signal_of_every_machine_can_be_named() {
        for entry in sim_machines::MACHINES {
            let signals = sim_components::Sim::new(entry, &entry.config()).unwrap().signal_infos();
            for signal in &signals {
                let formula = Formula { text: format!("2*{}", signal.id), ..Formula::default() };
                assert_eq!(
                    formula.parse(&signals).map(|p| p.unit).as_ref(),
                    Ok(&signal.unit),
                    "{}: {}",
                    entry.id,
                    signal.id
                );
            }
        }
    }
}
