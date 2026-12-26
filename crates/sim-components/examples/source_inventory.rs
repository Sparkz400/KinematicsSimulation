//! Source audit, run from a checkout. One JSON object per line. Only read
//! versioned files. Code hits are candidates for review, not inferred facts.
use serde_json::json;
use sim_components::provenance::inventory;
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

// Distinguish a file's role from a stated source. Never attribute a
// legacy fallback to the manufacturer or propagate it to a live config.
fn classification(file: &str, row: &sim_components::provenance::Input) -> &'static str {
    match row.coverage() {
        "switch" => return "switch",
        "bound" => return "interval",
        _ => {}
    }
    let path = row.path.as_str();
    if row.source != sim_components::marks::Source::NotStated {
        return row.source.id();
    }
    match () {
        _ if matches!(path, "schema_version" | "version") => "format",
        _ if file.contains("/tests/") => "unverified-fixture",
        _ if file.contains("/simple/") || file.ends_with("/simple.toml") => "slider-setting",
        _ if file.ends_with("/sound.toml") => "sound-design",
        _ if file.ends_with("/upgrades.toml") => "legacy-default",
        _ if file.ends_with("/design.toml") && path.ends_with(".count") => "design-count",
        _ if file.ends_with("/design.toml") => "design-assumption",
        _ if file.ends_with("/validation.toml") => "validation-setting",
        _ if file.starts_with("examples/") || file.starts_with("datasets/example-synthetic-") => "example",
        _ if file.starts_with("datasets/template/") => "template",
        _ if file.ends_with("/faults.toml") && path == "mains_frequency_hz" => "scenario-setting",
        _ => "unknown",
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let list = Command::new("git")
        .current_dir(&root)
        .args([
            "ls-files",
            "-z",
            "--",
            "crates",
            "machines",
            "catalog",
            "datasets",
            "examples",
            "docs/development/estimates-and-open-items.md",
        ])
        .output()?;
    if !list.status.success() {
        return Err("git ls-files failed".into());
    }
    let mut out = BufWriter::new(std::io::stdout().lock());
    for name in std::str::from_utf8(&list.stdout)?.split_terminator('\0') {
        let config = name.ends_with(".toml") && !name.ends_with("/Cargo.toml");
        let code = name.ends_with(".rs");
        if !config && !code && !name.ends_with("/estimates-and-open-items.md") {
            continue;
        }
        let text = std::fs::read_to_string(root.join(name))?;
        if code {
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
        if config {
            let cfg = text.parse::<toml::Table>().map_err(|e| format!("{name}: {e:?}"))?;
            for row in inventory(&text, &cfg, None) {
                writeln!(
                    out,
                    "{}",
                    json!({"kind":"input","file":name,"path":row.path,"value":row.value.to_string(),
                    "class":classification(name,&row),"source":row.source.id(),"bounds":row.bounds,"coverage":row.coverage()})
                )?;
            }
        }
        for (i, line) in text.lines().enumerate() {
            let lower = line.to_lowercase();
            let kind = if config {
                // Includes catalogue methods in strings, and comments on entire groups.
                if !["[estimate]", "[chosen]", "placeholder"].iter().any(|tag| lower.contains(tag)) {
                    continue;
                }
                "annotation"
            } else if code {
                if ![
                    "estimat",
                    "placeholder",
                    "assum",
                    "shortcut:",
                    "heuristic",
                    "empirical",
                    "chosen",
                    "approx",
                    "neglect",
                ]
                .iter()
                .any(|tag| lower.contains(tag))
                    && !(line.contains("const ") && line.contains("f64"))
                {
                    continue;
                }
                "review"
            } else {
                if line.trim().is_empty() {
                    continue;
                }
                "register"
            };
            writeln!(out, "{}", json!({"kind":kind,"file":name,"line":i+1,"text":line.trim()}))?;
        }
    }
    out.flush()?;
    Ok(())
}
