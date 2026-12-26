//! Source audit, run from a checkout. One JSON object per line. Only read
//! versioned files. Code hits are candidates for review, not inferred facts.
use serde_json::json;
use sim_components::provenance::inventory;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::process::Command;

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
        let code = name.ends_with(".rs") && name.contains("/src/");
        if !config && !code && !name.ends_with("/estimates-and-open-items.md") {
            continue;
        }
        let text = std::fs::read_to_string(root.join(name))?;
        if config {
            let cfg = text.parse::<toml::Table>().map_err(|e| format!("{name}: {e:?}"))?;
            for row in inventory(&text, &cfg, None) {
                writeln!(
                    out,
                    "{}",
                    json!({"kind":"input","file":name,"path":row.path,"value":row.value.to_string(),
                    "source":row.source.id(),"bounds":row.bounds,"coverage":row.coverage()})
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
