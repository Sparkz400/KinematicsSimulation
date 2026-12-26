//! Source audit, run from a checkout. One JSON object per line. Only read
//! versioned files. Code hits are candidates for review, not inferred facts.
use serde_json::json;
use sim_components::provenance::inventory;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::process::Command;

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
