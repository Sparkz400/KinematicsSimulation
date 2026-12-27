//! Tables as an Excel workbook (Office Open XML, ECMA-376), one sheet per table: numbers as numbers, texts as texts no
//! program runs as a formula, the header row in bold and frozen.

use super::xml;
use std::fmt::Write;

/// What a sheet holds, by Excel's limits: rows, and characters in a cell.
const MOST_ROWS: usize = 1_048_576;
const MOST_CHARS: usize = 32_767;
/// Columns that name something: a part number of digits alone is no quantity.
const NAMES: [&str; 9] = ["unit", "part_number", "name", "maker", "variant", "base", "note", "part", "solid"];

#[derive(Debug, Clone, PartialEq)]
pub enum Cell {
    Empty,
    Number(f64),
    Text(String),
}

/// A table: its name and its rows, the header first.
#[derive(Debug, Clone, PartialEq)]
pub struct Sheet {
    pub name: String,
    pub rows: Vec<Vec<Cell>>,
}

impl Sheet {
    /// The table of a CSV text (RFC 4180): a field that is a number becomes one; `x[m]` in the header reads `x [m]`.
    pub fn of_csv(name: &str, csv: &str) -> Self {
        // One command's table has tabs between its fields.
        let first = csv.lines().next().unwrap_or_default();
        let mut fields = split(csv, if first.contains('\t') && !first.contains(',') { '\t' } else { ',' }).into_iter();
        let header = fields.next().unwrap_or_default();
        let named: Vec<bool> = header.iter().map(|h| NAMES.contains(&h.as_str())).collect();
        let spaced = |h: String| match h.split_once('[') {
            Some((what, "]")) if !what.is_empty() => what.into(),
            Some((what, unit)) if !what.ends_with(' ') && !what.is_empty() => format!("{what} [{unit}"),
            _ => h,
        };
        let cell = |(k, field): (usize, String)| match number(&field) {
            _ if field.is_empty() => Cell::Empty,
            Some(v) if !named.get(k).is_some_and(|n| *n) => Cell::Number(v),
            _ => Cell::Text(field),
        };
        let first = header.into_iter().map(|h| Cell::Text(spaced(h))).collect();
        let rest = fields.map(|row| row.into_iter().enumerate().map(cell).collect());
        Self { name: name.into(), rows: std::iter::once(first).chain(rest).collect() }
    }
}

/// The fields of a CSV text, row by row; an empty line is none.
fn split(csv: &str, between: char) -> Vec<Vec<String>> {
    let (mut rows, mut row, mut field, mut quoted) = (Vec::new(), Vec::new(), String::new(), false);
    let mut chars = csv.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '"' if quoted && chars.peek() == Some(&'"') => {
                chars.next();
                field.push('"');
            }
            '"' if quoted || field.is_empty() => quoted = !quoted,
            c if c == between && !quoted => row.push(std::mem::take(&mut field)),
            '\r' if !quoted && chars.peek() == Some(&'\n') => {}
            '\n' if !quoted => {
                row.push(std::mem::take(&mut field));
                rows.push(std::mem::take(&mut row));
            }
            c => field.push(c),
        }
    }
    if !field.is_empty() || !row.is_empty() {
        row.push(field);
        rows.push(row);
    }
    rows.retain(|r| r.iter().any(|f| !f.is_empty()));
    rows
}

/// A field that is a quantity: digits with a sign, a point and an exponent. Not `007`, `inf`, or more digits than a
/// cell keeps, which a number would change.
fn number(field: &str) -> Option<f64> {
    let bare = field.strip_prefix(['-', '+']).unwrap_or(field);
    let digits = bare.split(['e', 'E']).next()?.chars().filter(char::is_ascii_digit).count();
    let mut start = bare.chars();
    let (first, second) = (start.next()?, start.next());
    let led = first == '0' && second.is_some_and(|c| c.is_ascii_digit());
    if !first.is_ascii_digit() || led || digits > 17 {
        return None;
    }
    field.parse().ok().filter(|v: &f64| v.is_finite())
}

/// `A`, `B`, ..., `Z`, `AA`: the column's letters.
fn column(mut k: usize) -> String {
    let mut out = Vec::new();
    loop {
        out.insert(0, b'A' + (k % 26) as u8);
        if k < 26 {
            return out.into_iter().map(char::from).collect();
        }
        k = k / 26 - 1;
    }
}

/// A sheet's name as Excel takes it, none used twice (it ignores the case): at most 31 characters, without `[]:*?/\`.
fn sheet_name(wanted: &str, used: &[String]) -> String {
    let clean: String =
        wanted.chars().map(|c| if "[]:*?/\\'".contains(c) || c.is_control() { ' ' } else { c }).collect();
    let clean = if clean.trim().is_empty() { "table".to_string() } else { clean.trim().to_string() };
    let taken = |name: &str| used.iter().any(|u| u.to_lowercase() == name.to_lowercase());
    let with = |tail: &str| clean.chars().take(31 - tail.len()).collect::<String>() + tail;
    (1..).map(|n| if n == 1 { with("") } else { with(&format!(" {n}")) }).find(|n| !taken(n)).unwrap_or(clean)
}

fn row(cells: &[Cell], at: usize, header: bool, out: &mut String) {
    _ = write!(out, "<row r=\"{at}\">");
    for (k, cell) in cells.iter().enumerate() {
        let place = format!("{}{at}", column(k));
        match cell {
            Cell::Number(v) if v.is_finite() => _ = write!(out, "<c r=\"{place}\"><v>{v}</v></c>"),
            Cell::Empty => {}
            cell => {
                let text = match cell {
                    Cell::Text(t) => t.chars().take(MOST_CHARS).collect(),
                    Cell::Number(v) => v.to_string(),
                    Cell::Empty => String::new(),
                };
                // Typed into again, a text that begins like a formula would become one: style 2 is Excel's leading quote.
                let style =
                    if header { 1 } else { 2 * usize::from(text.starts_with(['=', '+', '-', '@', '\t', '\r'])) };
                _ = write!(
                    out,
                    "<c r=\"{place}\" s=\"{style}\" t=\"inlineStr\"><is><t xml:space=\"preserve\">{}</t></is></c>",
                    xml(&text)
                );
            }
        }
    }
    out.push_str("</row>");
}

const HEAD: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n";
const MAIN: &str = "http://schemas.openxmlformats.org/spreadsheetml/2006/main";
const RELATED: &str = "http://schemas.openxmlformats.org/officeDocument/2006/relationships";
const PACKAGE: &str = "http://schemas.openxmlformats.org/package/2006";

/// The workbook of the sheets. A table of more rows than a sheet holds goes on in the next, under its header again.
pub fn write(sheets: &[Sheet]) -> Vec<u8> {
    let (mut names, mut files): (Vec<String>, Vec<(String, Vec<u8>)>) = (Vec::new(), Vec::new());
    for sheet in sheets {
        let empty = Vec::new();
        let (header, rows) = sheet.rows.split_first().unwrap_or((&empty, &[]));
        let parts: Vec<&[Vec<Cell>]> = if rows.is_empty() { vec![rows] } else { rows.chunks(MOST_ROWS - 1).collect() };
        for part in parts {
            names.push(sheet_name(&sheet.name, &names));
            let mut out = format!(
                "{HEAD}<worksheet xmlns=\"{MAIN}\"><sheetViews><sheetView workbookViewId=\"0\"><pane ySplit=\"1\" \
                 topLeftCell=\"A2\" activePane=\"bottomLeft\" state=\"frozen\"/></sheetView></sheetViews>"
            );
            if !header.is_empty() {
                out.push_str("<cols>");
                for (k, cell) in header.iter().enumerate() {
                    let long = if let Cell::Text(t) = cell { t.chars().count() } else { 0 };
                    let n = k + 1;
                    _ = write!(
                        out,
                        "<col min=\"{n}\" max=\"{n}\" width=\"{}\" customWidth=\"1\"/>",
                        (long + 2).clamp(12, 50)
                    );
                }
                out.push_str("</cols>");
            }
            out.push_str("<sheetData>");
            row(header, 1, true, &mut out);
            part.iter().enumerate().for_each(|(k, cells)| row(cells, k + 2, false, &mut out));
            out.push_str("</sheetData></worksheet>");
            files.push((format!("xl/worksheets/sheet{}.xml", names.len()), out.into_bytes()));
        }
    }
    let count = names.len();
    let each = |f: &dyn Fn(usize) -> String| (1..=count).map(f).collect::<String>();
    let types = format!(
        "{HEAD}<Types xmlns=\"{PACKAGE}/content-types\"><Default Extension=\"rels\" \
         ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/><Override PartName=\"/xl/workbook.xml\" \
         ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml\"/><Override \
         PartName=\"/xl/styles.xml\" \
         ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml\"/>{}</Types>",
        each(&|n| format!(
            "<Override PartName=\"/xl/worksheets/sheet{n}.xml\" \
             ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml\"/>"
        ))
    );
    let rels = format!(
        "{HEAD}<Relationships xmlns=\"{PACKAGE}/relationships\"><Relationship Id=\"rId1\" \
         Type=\"{RELATED}/officeDocument\" Target=\"xl/workbook.xml\"/></Relationships>"
    );
    let workbook = format!(
        "{HEAD}<workbook xmlns=\"{MAIN}\" xmlns:r=\"{RELATED}\"><sheets>{}</sheets></workbook>",
        each(&|n| format!("<sheet name=\"{}\" sheetId=\"{n}\" r:id=\"rId{n}\"/>", xml(&names[n - 1])))
    );
    let book_rels = format!(
        "{HEAD}<Relationships xmlns=\"{PACKAGE}/relationships\">{}<Relationship Id=\"rId{}\" Type=\"{RELATED}/styles\" \
         Target=\"styles.xml\"/></Relationships>",
        each(&|n| format!(
            "<Relationship Id=\"rId{n}\" Type=\"{RELATED}/worksheet\" Target=\"worksheets/sheet{n}.xml\"/>"
        )),
        count + 1
    );
    // Style 0 plain, 1 the header's bold, 2 a text with Excel's leading quote (number format 49, text).
    let styles = format!(
        "{HEAD}<styleSheet xmlns=\"{MAIN}\"><fonts count=\"2\"><font><sz val=\"11\"/><name val=\"Calibri\"/></font>\
         <font><b/><sz val=\"11\"/><name val=\"Calibri\"/></font></fonts><fills count=\"2\"><fill><patternFill \
         patternType=\"none\"/></fill><fill><patternFill patternType=\"gray125\"/></fill></fills><borders \
         count=\"1\"><border><left/><right/><top/><bottom/><diagonal/></border></borders><cellStyleXfs count=\"1\"><xf \
         numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\"/></cellStyleXfs><cellXfs count=\"3\"><xf numFmtId=\"0\" \
         fontId=\"0\" fillId=\"0\" borderId=\"0\" xfId=\"0\"/><xf numFmtId=\"0\" fontId=\"1\" fillId=\"0\" borderId=\"0\" \
         xfId=\"0\" applyFont=\"1\"/><xf numFmtId=\"49\" fontId=\"0\" fillId=\"0\" borderId=\"0\" xfId=\"0\" \
         quotePrefix=\"1\" applyNumberFormat=\"1\"/></cellXfs><cellStyles count=\"1\"><cellStyle name=\"Normal\" xfId=\"0\" \
         builtinId=\"0\"/></cellStyles></styleSheet>"
    );
    let mut all: Vec<(String, Vec<u8>)> = vec![
        ("[Content_Types].xml".into(), types.into_bytes()),
        ("_rels/.rels".into(), rels.into_bytes()),
        ("xl/workbook.xml".into(), workbook.into_bytes()),
        ("xl/_rels/workbook.xml.rels".into(), book_rels.into_bytes()),
        ("xl/styles.xml".into(), styles.into_bytes()),
    ];
    all.extend(files);
    sim_core::zip::zip(&all)
}
