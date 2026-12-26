//! Source locations of Rust numeric literals for tools/inventory.py.
use serde_json::json;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::process::Command;

// Walk tokens, including bodies of macros and attributes. A text search misses
// unnamed constants and counts numbers in comments, identifiers and path names.
fn literals(tokens: proc_macro2::TokenStream, emit: &mut impl FnMut(usize, usize, String)) {
    use proc_macro2::TokenTree;
    for token in tokens {
        match token {
            TokenTree::Group(g) => literals(g.stream(), emit),
            TokenTree::Literal(l) => {
                let text = l.to_string();
                if text.starts_with(|c: char| c.is_ascii_digit()) {
                    let pos = l.span().start();
                    emit(pos.line, pos.column + 1, text);
                }
            }
            _ => {}
        }
    }
}

#[test]
fn literal_locations() {
    let code = "// 2\nfn x1() { f!(1.2e-7, 0x7f_u8, \"123\"); /* 4 */ }";
    let mut hits = vec![];
    literals(code.parse().unwrap(), &mut |l, c, v| hits.push((l, c, v)));
    assert_eq!(hits, [(2, 14, "1.2e-7".to_string()), (2, 22, "0x7f_u8".to_string())]);
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let list = Command::new("git")
        .current_dir(&root)
        .args(["ls-files", "-z", "--", "crates", "machines", "catalog", "datasets", "examples"])
        .output()?;
    if !list.status.success() {
        return Err("git ls-files failed".into());
    }
    let mut out = BufWriter::new(std::io::stdout().lock());
    for name in std::str::from_utf8(&list.stdout)?.split_terminator('\0').filter(|n| n.ends_with(".rs")) {
        let text = std::fs::read_to_string(root.join(name))?;
        let lines: Vec<_> = text.lines().collect();
        let tokens = text.parse().map_err(|e| format!("{name}: {e}"))?;
        let mut rows = vec![];
        literals(tokens, &mut |line, column, value| {
            rows.push(json!({"kind":"literal","file":name,"line":line,"column":column,
                    "value":value,"text":lines[line-1].trim(),"source":"review"}));
        });
        for row in rows {
            writeln!(out, "{row}")?;
        }
    }
    out.flush()?;
    Ok(())
}
