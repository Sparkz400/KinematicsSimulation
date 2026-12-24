//! The clear text of a STEP file (ISO 10303-21): where each entity stands, and its parameters when they are asked for.
//! Nothing is kept of an entity but its place in the text, so that a file of many megabytes takes little more than itself.

use std::cell::Cell;
use std::collections::HashMap;

/// A parameter. `$` and `*` are both `Null`.
#[derive(Debug, Clone, PartialEq)]
pub enum Value<'a> {
    Null,
    Num(f64),
    /// As it stands in the file, without the quotes (`text`).
    Str(&'a [u8]),
    Enum(&'a [u8]),
    Ref(u64),
    List(Vec<Value<'a>>),
    /// `LENGTH_MEASURE(25.4)`
    Typed(Vec<Value<'a>>),
}

impl<'a> Value<'a> {
    pub fn num(&self) -> Option<f64> {
        match self {
            Value::Num(v) => Some(*v),
            Value::Typed(v) => v.first()?.num(),
            _ => None,
        }
    }
    pub fn id(&self) -> Option<u64> {
        if let Value::Ref(id) = self { Some(*id) } else { None }
    }
    pub fn list(&self) -> Option<&[Value<'a>]> {
        if let Value::List(list) = self { Some(list) } else { None }
    }
    pub fn text(&self) -> String {
        if let Value::Str(raw) = self { text(raw) } else { String::new() }
    }
    /// `.T.` and `.F.`
    pub fn flag(&self) -> Option<bool> {
        match self {
            Value::Enum(b"T") => Some(true),
            Value::Enum(b"F") => Some(false),
            _ => None,
        }
    }
    /// Every reference in it, however deep.
    pub fn refs(&self, out: &mut Vec<u64>) {
        match self {
            Value::Ref(id) => out.push(*id),
            Value::List(list) | Value::Typed(list) => list.iter().for_each(|v| v.refs(out)),
            _ => {}
        }
    }
}

/// An entity: one record, or several for a complex instance `#1=(A(..)B(..))`.
#[derive(Debug, Clone, PartialEq)]
pub struct Entity<'a>(pub Vec<(&'a str, Vec<Value<'a>>)>);

impl<'a> Entity<'a> {
    /// The parameters of the record `kind`.
    pub fn part(&self, kind: &str) -> Option<&[Value<'a>]> {
        self.0.iter().find(|(name, _)| *name == kind).map(|(_, args)| args.as_slice())
    }
    /// The name of the only record, or of the first.
    pub fn kind(&self) -> &'a str {
        self.0.first().map_or("", |(name, _)| name)
    }
    /// Parameter `i` of the first record.
    pub fn arg(&self, i: usize) -> &Value<'a> {
        self.0.first().and_then(|(_, args)| args.get(i)).unwrap_or(&Value::Null)
    }
}

/// Names are read so far, in bytes: one may be as long as the file and stand at everything in it.
const LONGEST: usize = 200;

/// Lists in lists: more than any schema has.
const DEEPEST: usize = 24;

pub struct File<'a> {
    text: &'a [u8],
    /// Number, and the text from behind the `=` up to the `;`, by number.
    index: Vec<(u64, usize, usize)>,
    kinds: HashMap<&'a str, Vec<u64>>,
    /// What work may still be done (some nanoseconds each): a damaged or hostile file ends in time.
    fuel: Cell<u64>,
    /// The file has its last line.
    pub whole: bool,
}

impl<'a> File<'a> {
    /// `None` where the text is no STEP file.
    pub fn new(text: &'a [u8]) -> Option<File<'a>> {
        let head = &text[..text.len().min(1000)];
        head.windows(12).find(|w| w == b"ISO-10303-21")?;
        let mut file = File {
            text,
            index: Vec::new(),
            kinds: HashMap::new(),
            fuel: Cell::new(2_000_000_000 + 500 * text.len() as u64),
            whole: false,
        };
        let mut scan = Scan { text, at: 0 };
        while let Some((start, end)) = scan.statement() {
            let mut one = Scan { text: &text[..end], at: start };
            one.space();
            if one.peek() != Some(b'#') {
                file.whole |= text[one.at..end].starts_with(b"END-ISO-10303-21");
                continue;
            }
            let Some(Value::Ref(id)) = one.value(0) else { continue };
            one.space();
            if one.peek() != Some(b'=') {
                continue;
            }
            one.at += 1;
            file.index.push((id, one.at, end));
            for kind in one.kinds() {
                file.kinds.entry(kind).or_default().push(id);
            }
        }
        file.index.sort_by_key(|entry| entry.0);
        Some(file)
    }

    /// Takes `work` from what may still be done; false where nothing is left.
    pub fn burn(&self, work: usize) -> bool {
        let left = self.fuel.get().saturating_sub(work as u64);
        self.fuel.set(left);
        left > 0
    }

    pub fn get(&self, id: u64) -> Option<Entity<'a>> {
        // What is not there is looked for as well.
        if !self.burn(100) {
            return None;
        }
        let at = self.index.binary_search_by_key(&id, |entry| entry.0).ok()?;
        let (_, start, end) = self.index[at];
        if !self.burn(10 * (end - start)) {
            return None;
        }
        let mut scan = Scan { text: &self.text[..end], at: start };
        scan.space();
        let several = scan.peek() == Some(b'(');
        scan.at += usize::from(several);
        let mut parts = Vec::new();
        loop {
            scan.space();
            let name = scan.word();
            if name.is_empty() {
                break;
            }
            scan.space();
            let Some(Value::List(args)) = scan.value(0) else { return None };
            parts.push((name, args));
            if !several {
                break;
            }
        }
        (!parts.is_empty()).then_some(Entity(parts))
    }

    /// The entities with a record `kind`, in the file's order.
    pub fn of(&self, kind: &str) -> &[u64] {
        self.kinds.get(kind).map_or(&[], Vec::as_slice)
    }

    /// `#12 PLANE`, for the user to find it.
    pub fn show(&self, id: u64) -> String {
        let kind = self.get(id).map_or("", |e| e.kind());
        format!("#{id} {}", &kind[..kind.len().min(LONGEST)])
    }
}

struct Scan<'a> {
    text: &'a [u8],
    at: usize,
}

impl<'a> Scan<'a> {
    fn peek(&self) -> Option<u8> {
        self.text.get(self.at).copied()
    }

    /// Over blanks and comments.
    fn space(&mut self) {
        while let Some(c) = self.peek() {
            if c.is_ascii_whitespace() {
                self.at += 1;
            } else if c == b'/' && self.text.get(self.at + 1) == Some(&b'*') {
                self.comment();
            } else {
                break;
            }
        }
    }

    fn comment(&mut self) {
        let rest = &self.text[self.at + 2..];
        self.at = rest.windows(2).position(|w| w == b"*/").map_or(self.text.len(), |n| self.at + n + 4);
    }

    /// Over a string or a binary from its opening quote on; what stands between the quotes, `None` without the closing one.
    fn quoted(&mut self) -> Option<&'a [u8]> {
        let quote = self.peek()?;
        let start = self.at + 1;
        self.at = start;
        loop {
            let c = self.peek()?;
            self.at += 1;
            if c == quote {
                if self.peek() != Some(quote) {
                    return Some(&self.text[start..self.at - 1]);
                }
                self.at += 1;
            }
        }
    }

    /// The next statement up to its `;`, which is left behind.
    fn statement(&mut self) -> Option<(usize, usize)> {
        let start = self.at;
        loop {
            match self.peek()? {
                b';' => {
                    self.at += 1;
                    return Some((start, self.at - 1));
                }
                b'\'' | b'"' => _ = self.quoted()?,
                b'/' if self.text.get(self.at + 1) == Some(&b'*') => self.comment(),
                _ => self.at += 1,
            }
        }
    }

    fn word(&mut self) -> &'a str {
        let rest = &self.text[self.at..];
        let n =
            rest.iter().position(|c| !(c.is_ascii_alphanumeric() || matches!(c, b'_' | b'!'))).unwrap_or(rest.len());
        self.at += n;
        std::str::from_utf8(&rest[..n]).unwrap_or("")
    }

    /// The names of the records of the entity from here on.
    fn kinds(&self) -> Vec<&'a str> {
        let mut scan = Scan { text: self.text, at: self.at };
        scan.space();
        if scan.peek() != Some(b'(') {
            return vec![scan.word()];
        }
        let (mut depth, mut out) = (0, Vec::new());
        while let Some(c) = scan.peek() {
            match c {
                b'\'' | b'"' => {
                    if scan.quoted().is_none() {
                        break;
                    }
                    continue;
                }
                b'/' if scan.text.get(scan.at + 1) == Some(&b'*') => {
                    scan.comment();
                    continue;
                }
                b'(' => depth += 1,
                b')' => depth -= 1,
                c if depth == 1 && c.is_ascii_alphabetic() => {
                    out.push(scan.word());
                    continue;
                }
                _ => {}
            }
            scan.at += 1;
        }
        out
    }

    fn value(&mut self, depth: usize) -> Option<Value<'a>> {
        self.space();
        let start = self.at;
        match self.peek()? {
            b'$' | b'*' => {
                self.at += 1;
                Some(Value::Null)
            }
            b'\'' => self.quoted().map(Value::Str),
            b'"' => self.quoted().map(|_| Value::Null),
            b'#' => {
                self.at += 1;
                self.word().parse().ok().map(Value::Ref)
            }
            b'.' if self.text.get(start + 1).is_some_and(|c| c.is_ascii_alphabetic()) => {
                self.at += 1;
                let word = self.word();
                (self.peek()? == b'.').then(|| self.at += 1)?;
                Some(Value::Enum(word.as_bytes()))
            }
            b'(' if depth < DEEPEST => {
                self.at += 1;
                let mut list = Vec::new();
                loop {
                    self.space();
                    match self.peek()? {
                        b')' => {
                            self.at += 1;
                            return Some(Value::List(list));
                        }
                        b',' => self.at += 1,
                        _ => list.push(self.value(depth + 1)?),
                    }
                }
            }
            c if c.is_ascii_alphabetic() => {
                self.word();
                self.space();
                // Only a list may follow: words after words would go as deep as there are any.
                self.peek().filter(|c| *c == b'(')?;
                match self.value(depth + 1)? {
                    Value::List(list) => Some(Value::Typed(list)),
                    _ => None,
                }
            }
            _ => {
                while self.peek().is_some_and(|c| c.is_ascii_digit() || b"+-.eE".contains(&c)) {
                    self.at += 1;
                }
                let number: f64 = std::str::from_utf8(&self.text[start..self.at]).ok()?.parse().ok()?;
                number.is_finite().then_some(Value::Num(number))
            }
        }
    }
}

/// A string of the file as it reads: `''`, `\\`, `\X\E4`, `\S\d`, `\X2\00E4\X0\` and `\X4\...\X0\` resolved; bytes past
/// ASCII, which the norm does not have but programs write, as UTF-8 or else Latin-1.
pub fn text(raw: &[u8]) -> String {
    let within = |end: &usize| raw.get(*end).is_none_or(|b| b & 0xC0 != 0x80);
    let raw = &raw[..(0..=raw.len().min(LONGEST)).rev().find(within).unwrap_or(0)];
    let raw: String = match std::str::from_utf8(raw) {
        Ok(text) => text.into(),
        Err(_) => raw.iter().map(|&b| b as char).collect(),
    };
    let mut out = String::new();
    let mut rest = raw.as_str();
    let hex = |s: &str| u32::from_str_radix(s, 16).ok();
    while let Some(c) = rest.chars().next() {
        let wide = if rest.starts_with("\\X2\\") { 4 } else { 8 };
        if rest.starts_with("''") || rest.starts_with("\\\\") {
            out.push(c);
            rest = &rest[2..];
        } else if rest.starts_with("\\X2\\") || rest.starts_with("\\X4\\") {
            let (code, after) = rest[4..].split_once("\\X0\\").unwrap_or((&rest[4..], ""));
            let units = code.as_bytes().chunks(wide).filter_map(|c| hex(std::str::from_utf8(c).ok()?));
            if wide == 4 {
                out.extend(char::decode_utf16(units.map(|u| u as u16)).map(|c| c.unwrap_or('\u{FFFD}')));
            } else {
                out.extend(units.map(|u| char::from_u32(u).unwrap_or('\u{FFFD}')));
            }
            rest = after;
        } else if let Some(code) = rest.strip_prefix("\\X\\").and_then(|r| hex(r.get(..2)?)) {
            out.extend(char::from_u32(code));
            rest = &rest[5..];
        } else if let Some(c) = rest.strip_prefix("\\S\\").and_then(|r| r.chars().next()).filter(char::is_ascii) {
            out.push((c as u8 | 0x80) as char);
            rest = &rest[4..];
        } else if rest.starts_with("\\P") && rest.as_bytes().get(3) == Some(&b'\\') {
            // The code page of `\S\`: Latin-1 is taken for all.
            rest = &rest[4..];
        } else {
            out.push(c);
            rest = &rest[c.len_utf8()..];
        }
    }
    out
}
