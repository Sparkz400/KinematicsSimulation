//! Numbers as people type and read them: a decimal comma or point, thousands with a space, a point or a comma. The
//! fields of the window all read through `parse`; what could mean two numbers is refused, never guessed.

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

/// The window writes a decimal comma (its language's "decimal-mark"). Its jobs read what was typed too.
static COMMA: AtomicBool = AtomicBool::new(false);

thread_local! {
    /// What a field was last given that is no number, until it is given one.
    static REFUSED: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// The decimal mark the window writes from now on, by the language's "decimal-mark".
pub fn set_mark(mark: &str) {
    COMMA.store(mark == ",", Relaxed);
}

/// The number `text` says, where `comma` is the reader's decimal mark. `None` for no number, and for one that could be
/// two: `1.234` where the comma is the mark may be a bit over one or over a thousand.
pub fn read(text: &str, comma: bool) -> Option<f64> {
    let text: String = text
        .trim()
        .chars()
        .filter(|c| !matches!(c, ' ' | '\u{a0}' | '\u{202f}' | '\u{2009}' | '\'' | '\u{2019}'))
        .map(|c| if c == '\u{2212}' { '-' } else { c })
        .collect();
    let (number, exponent) = match text.split_once(['e', 'E']) {
        Some((number, exponent)) => (number, exponent.parse::<i32>().ok()?),
        None => (text.as_str(), 0),
    };
    let (minus, digits) = match number.strip_prefix('-') {
        Some(rest) => ("-", rest),
        None => ("", number.strip_prefix('+').unwrap_or(number)),
    };
    let known = |c: char| c.is_ascii_digit() || c == '.' || c == ',';
    if !digits.contains(|c: char| c.is_ascii_digit()) || !digits.chars().all(known) {
        return None;
    }
    let count = |mark: char| digits.matches(mark).count();
    let mark = match (count('.'), count(',')) {
        (0, 0) => None,
        // The last one is the decimal mark, the other one groups the thousands.
        (points, commas) if points > 0 && commas > 0 => digits.chars().rev().find(|c| !c.is_ascii_digit()),
        (1, 0) => Some('.'),
        (0, 1) => Some(','),
        // The same mark twice or more can only group.
        _ => None,
    };
    let group = if mark == Some('.') { ',' } else { '.' };
    let (whole, rest) = match mark {
        Some(mark) => digits.split_once(mark)?,
        None => (digits, ""),
    };
    if !rest.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let group = if mark.is_none() && whole.contains(',') { ',' } else { group };
    let groups: Vec<&str> = whole.split(group).collect();
    let grouped = groups.len() == 1 || (1..=3).contains(&groups[0].len()) && groups[1..].iter().all(|g| g.len() == 3);
    if !grouped || groups.iter().any(|g| !g.chars().all(|c| c.is_ascii_digit())) {
        return None;
    }
    let own = if comma { ',' } else { '.' };
    let leads = (1..=3).contains(&whole.len()) && !whole.starts_with('0');
    if mark.is_some_and(|mark| mark != own) && groups.len() == 1 && leads && rest.len() == 3 {
        return None;
    }
    format!("{minus}{}.{rest}0e{exponent}", groups.concat()).parse().ok().filter(|v: &f64| v.is_finite())
}

/// `read` for a text typed in the window's language.
pub fn typed(text: &str) -> Option<f64> {
    read(text, COMMA.load(Relaxed))
}

/// A typed "path = value" as TOML has it: a number with a comma as the reader means it, all else as it is. The number
/// where it is none.
pub fn assignment(text: &str) -> Result<String, String> {
    let Some((path, value)) = text.split_once('=') else { return Ok(text.to_string()) };
    let value = value.trim();
    let number =
        value.chars().all(|c| c.is_ascii_digit() || matches!(c, '.' | ',' | '+' | '-' | 'e' | 'E' | ' ' | '\''));
    if !(number && value.contains(',')) {
        return Ok(text.to_string());
    }
    typed(value).map(|v| format!("{path}= {v:?}")).ok_or(value.to_string())
}

/// `typed` for the window's fields (`DragValue::custom_parser`); what is refused is kept for `refused`.
pub fn parse(text: &str) -> Option<f64> {
    let value = typed(text);
    REFUSED.set((value.is_none() && !text.trim().is_empty()).then(|| text.trim().to_string()));
    value
}

/// The text a field refused and was left with, once.
pub fn refused() -> Option<String> {
    REFUSED.take()
}

/// `text` with the decimal mark of the window's language in its numbers.
pub fn shown(text: &str) -> String {
    if COMMA.load(Relaxed) { with_comma(text) } else { text.to_string() }
}

/// `text` with a decimal comma in its numbers, as an Excel set to German reads them. Not in what only looks like one: a
/// version, an article number, a file's name.
pub fn with_comma(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = bytes.to_vec();
    let part = |b: u8| b.is_ascii_digit() || b == b'.' || b == b',';
    let mut i = 0;
    while i < bytes.len() {
        if !part(bytes[i]) {
            i += 1;
            continue;
        }
        let end = (i..bytes.len()).find(|j| !part(bytes[*j])).unwrap_or(bytes.len());
        // The full stop or comma behind a number is the sentence's.
        let run = text[i..end].trim_end_matches(['.', ',']);
        // A sign belongs to the number only where nothing it could join stands before it.
        let word = |b: u8| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'/' | b'\\' | b')') || b >= 0x80;
        let before = match i.checked_sub(1).map(|j| bytes[j]) {
            Some(b'-') => i.checked_sub(2).map(|j| bytes[j]).is_some_and(word),
            // Also behind a sign of more than one byte (±, a space that does not break).
            Some(b) => b.is_ascii_alphanumeric() || matches!(b, b'_' | b'/' | b'\\'),
            None => false,
        };
        let after = matches!(bytes.get(end), Some(b'/' | b'\\' | b'_' | b'-'));
        if let Some((whole, rest)) = run.split_once('.')
            && !before
            && !after
            && [whole, rest].iter().all(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
        {
            out[i + whole.len()] = b',';
        }
        i = end;
    }
    // Only ASCII was replaced by ASCII.
    String::from_utf8(out).unwrap_or_else(|_| text.to_string())
}

/// A row of a CSV file, with semicolons between its cells and a decimal comma in them where `comma` asks for it, as an
/// Excel set to German opens it; `head` for the row of names, whose points stay.
pub fn csv_row(row: String, comma: bool, head: bool) -> String {
    match (comma, head) {
        (false, _) => row,
        (true, true) => row.replace(',', ";"),
        (true, false) => row.replace(',', ";").replace('.', ","),
    }
}

/// `csv_row` for a whole table under its row of names.
pub fn csv(text: String, comma: bool) -> String {
    if !comma {
        return text;
    }
    text.lines().enumerate().map(|(i, row)| csv_row(row.to_string(), comma, i == 0) + "\n").collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_number_is_read_right_or_refused() {
        for (text, value) in [
            ("1,5", 1.5),
            ("1.5", 1.5),
            (" -0,25 ", -0.25),
            ("\u{2212}2.5", -2.5),
            ("+3", 3.0),
            (".5", 0.5),
            (",5", 0.5),
            ("7.", 7.0),
            ("1.234,5", 1234.5),
            ("1,234.5", 1234.5),
            ("1.234.567", 1234567.0),
            ("1,234,567", 1234567.0),
            ("1.234.567,25", 1234567.25),
            ("1 234,5", 1234.5),
            ("1\u{a0}234.5", 1234.5),
            ("12'345.5", 12345.5),
            ("1,5e-3", 1.5e-3),
            ("2E3", 2000.0),
            ("0.125", 0.125),
            ("0,125", 0.125),
            ("1234.567", 1234.567),
        ] {
            assert_eq!((read(text, true), read(text, false)), (Some(value), Some(value)), "{text}");
        }
        // One mark with three digits behind it: the reader's own is the decimal mark, the other could be either.
        assert_eq!((read("1,234", true), read("1,234", false)), (Some(1.234), None));
        assert_eq!((read("1.234", true), read("1.234", false)), (None, Some(1.234)));
        for text in [
            "",
            "-",
            ".",
            ",",
            "abc",
            "1.2.3",
            "1,23,456",
            "1.234,5,6",
            "12.34,5",
            "1234.567,8",
            "1,,5",
            "1.2,3.4",
            "nan",
            "inf",
            "1e",
            "1e400",
            "0x10",
            "1/2",
            "5 mm",
            "1,234.5.6",
            ".123,4",
        ] {
            assert_eq!((read(text, true), read(text, false)), (None, None), "{text}");
        }
    }

    /// What a field shows in either language reads back as the same number.
    #[test]
    fn what_is_shown_is_read_back() {
        for value in [0.0, 1.234, -12.345, 1234.567, 123.456, 1e-5, 99999.125] {
            let text = format!("{value}");
            assert_eq!(read(&with_comma(&text), true), Some(value), "{text}");
            assert_eq!(read(&text, false), Some(value), "{text}");
        }
    }

    #[test]
    fn only_numbers_get_the_comma() {
        for (text, with) in [
            ("1.5", "1,5"),
            ("-0.25 N m (3.10e-5)", "-0,25 N m (3,10e-5)"),
            ("Motor A: 1.5000 > 1.2000", "Motor A: 1,5000 > 1,2000"),
            ("±0.12 / +1.5 %", "±0,12 / +1,5 %"),
            ("x\u{a0}2.5\u{b0}", "x\u{a0}2,5\u{b0}"),
            ("It took 2.5. Then", "It took 2,5. Then"),
            ("version 1.2.0, v1.2", "version 1.2.0, v1.2"),
            ("6SL3210-1.5 25.toml", "6SL3210-1.5 25.toml"),
            (r"D:\1.5\run 2.csv", r"D:\1.5\run 2.csv"),
            ("motors.0.mass_kg 7", "motors.0.mass_kg 7"),
        ] {
            assert_eq!(with_comma(text), with);
        }
    }

    #[test]
    fn a_refused_text_is_told_once() {
        set_mark(",");
        assert_eq!((parse("1.234"), refused(), refused()), (None, Some("1.234".into()), None));
        // Corrected before anyone asked: nothing to tell.
        assert_eq!((parse("1.234"), parse("1.2345"), refused()), (None, Some(1.2345), None));
        assert_eq!(shown("1.5"), "1,5");
        assert_eq!(assignment("mass.payload_kg = 1,234").as_deref(), Ok("mass.payload_kg = 1.234"));
        assert_eq!(assignment("mass.payload_kg=1.234,5").as_deref(), Ok("mass.payload_kg= 1234.5"));
        // TOML is typed there: its point is a point, and its lists have commas.
        for same in ["mass.payload_kg = 1.234", "start.pose = [0.5, 0.25]", "a.b = \"1,5\"", "nonsense"] {
            assert_eq!(assignment(same).as_deref(), Ok(same));
        }
        assert_eq!(assignment("mass.payload_kg = 1,2,3"), Err("1,2,3".into()));
        set_mark(".");
        assert_eq!(assignment("mass.payload_kg = 1,234"), Err("1,234".into()));
        assert_eq!(shown("1.5"), "1.5");
    }
}
