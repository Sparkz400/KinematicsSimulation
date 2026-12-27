//! `project`: a customer's project from its requirements to the offer (`sim_components::project`).

use super::{
    Args, Failure, before_parts, io, judged, machine_and_config, named_config, names_part, output, read_as,
    resized_and_set, write_file,
};
use sim_components::project::{QUANTITIES, VARIANT_STATUS, met_key};
use sim_core::Translations;
use sim_core::upgrade::Kind;
use sim_machines::project;
use std::path::Path;

/// A field of a CSV line, quoted where it must be: names and notes are the user's.
pub(super) fn field(text: &str) -> String {
    if text.contains([',', '"', '\n', '\r']) { format!("\"{}\"", text.replace('"', "\"\"")) } else { text.into() }
}

pub(super) fn project(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let wrong = |e: String| Failure("cli-error-project", e);
    let word = |n: usize| args.positional(n).ok_or(Failure("cli-usage", String::new()));
    let folder = Path::new(word(2)?);
    match word(1)? {
        "new" => {
            let name = folder.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
            let path = project::new(folder, args.option("--name").unwrap_or(&name)).map_err(wrong)?;
            eprintln!("{}", tr.tr_arg("cli-project-written", &path.display().to_string()));
            Ok(())
        }
        "add" => {
            // The rest of the command line names the machine as it does for every other command.
            let mut words = args.0.clone();
            for word in ["project", "add"] {
                words.remove(words.iter().position(|w| w == word).unwrap_or(0));
            }
            let rest = Args(words);
            let (entry, mut cfg) = named_config(&rest)?;
            before_parts(&rest, entry, &mut cfg)?;
            let cfg = resized_and_set(&rest, entry, &cfg)?;
            // A value set on top of a part's own would be the part's again when the project is read. (What a part's
            // resolution works out from the others, the loops' gains, may differ: as with a config file.)
            let (read_back, asked) = (sim_components::catalog::resolve(entry, &cfg)?, machine_and_config(&rest)?.1);
            for assignment in rest.options("--set").iter().chain(&rest.options("--resize")) {
                let path = assignment.split('=').next().unwrap_or("").trim();
                if !names_part(assignment) && read_back.get(path).ok() != asked.get(path).ok() {
                    return Err(Failure("cli-error-project-part", assignment.to_string()));
                }
            }
            let text = match args.option("--config") {
                Some(file) => read_as(Kind::Config, file)?,
                None => entry.default_config.to_string(),
            };
            let name = args.option("--name").unwrap_or(entry.id);
            let change = tr.tr_arg("project-change-added", name);
            let path = project::add(folder, name, entry, &text, &cfg, &change).map_err(wrong)?;
            eprintln!("{}", tr.tr_arg("cli-project-written", &path.display().to_string()));
            Ok(())
        }
        "status" => {
            let (name, status) = (word(3)?, word(4)?);
            if !VARIANT_STATUS.contains(&status) {
                return Err(Failure("cli-error-choice", format!("{status} ({})", VARIANT_STATUS.join(", "))));
            }
            let said = format!("{name}: {}", tr.tr(&format!("variant-status-{status}")));
            project::set_status(folder, name, status, &tr.tr_arg("project-change-status", &said)).map_err(wrong)
        }
        "history" => {
            let found = project::load(folder).map_err(wrong)?;
            let named = args.positional(3);
            let base = found
                .variants
                .iter()
                .position(|v| named.is_none_or(|n| v.name == n))
                .ok_or_else(|| Failure("cli-error-project-variant", named.unwrap_or("").into()))?;
            let reference = &found.variants[base].name;
            let diffs = found.differences(base).map_err(wrong)?;
            let mut out = output(args, "--out")?;
            writeln!(out, "kind,base,variant,machine,status,key,before,after,date,note").map_err(io)?;
            let mut write = |row: [&str; 10]| writeln!(out, "{}", row.map(field).join(",")).map_err(io);
            for (v, items) in found.variants.iter().zip(diffs) {
                write(["variant", reference, &v.name, v.entry.id, &v.status, "", "", "", "", &v.note])?;
                for d in items {
                    write([
                        "input",
                        reference,
                        &v.name,
                        v.entry.id,
                        &v.status,
                        &d.key,
                        d.before.as_deref().unwrap_or(""),
                        d.after.as_deref().unwrap_or(""),
                        "",
                        "",
                    ])?;
                }
            }
            for c in found.changes {
                write(["change", "", "", "", "", "", "", "", &c.date, &c.text])?;
            }
            out.flush().map_err(io)
        }
        "check" => {
            let found = project::load(folder).map_err(wrong)?;
            let checked = found.check();
            let mut out = output(args, "--out")?;
            let mut head = ["variant", "status", "machine", "result", "failing_checks"].join(",");
            for r in &found.requirements {
                let unit = QUANTITIES.iter().find(|(q, _)| *q == r.of).map_or("", |(_, unit)| unit);
                let unit = if unit.is_empty() { String::new() } else { format!(" [{unit}]") };
                head += &format!(",{},{}", field(&format!("{}{unit}", r.name)), field(&format!("{} ok", r.name)));
            }
            writeln!(out, "{head}").map_err(io)?;
            let said = |ok: Option<bool>| ok.map_or("open", |ok| if ok { "ok" } else { "FAIL" });
            let mut met = Vec::new();
            for (v, c) in found.variants.iter().zip(&checked) {
                let failing = c.facts.as_ref().map_or_else(|e| e.clone(), |f| f.failing().join(" "));
                let mut row = [&v.name, &v.status, v.entry.id, said(c.meets()), &failing].map(field).join(",");
                for h in &c.held {
                    row += &format!(",{},{}", h.value.map_or(String::new(), super::significant), said(h.ok));
                }
                writeln!(out, "{row}").map_err(io)?;
                if c.meets() == Some(true) && v.status != "rejected" {
                    met.push(v.name.as_str());
                }
                let unpriced = c.facts.as_ref().map_or(Vec::new(), |f| {
                    let open = found.priced(f).rows.into_iter().filter(|row| row.3.is_none());
                    open.map(|row| row.0).collect::<Vec<_>>()
                });
                if found.prices.is_some() && !unpriced.is_empty() {
                    let said = format!("{}: {}", v.name, unpriced.join(", "));
                    eprintln!("{}", tr.tr_arg("project-incomplete", &said));
                }
            }
            match met.is_empty() {
                true => eprintln!("{}", tr.tr("project-meets-none")),
                false => eprintln!("{}", tr.tr_arg("project-meets", &met.join(", "))),
            }
            judged(!met.is_empty());
            out.flush().map_err(io)
        }
        "offer" => {
            let path = args.option("--out").ok_or(Failure("cli-error-missing-value", "--out".into()))?;
            let mut found = project::load(folder).map_err(wrong)?;
            // The variant named, else the one chosen, else the only one.
            let named = args.positional(3);
            let is = |v: &sim_components::project::Variant| named.map_or(v.status == "chosen", |n| v.name == n);
            let at = found.variants.iter().position(is).or((named.is_none() && found.variants.len() == 1).then_some(0));
            let at = at.ok_or_else(|| Failure("cli-error-project-variant", named.unwrap_or("").into()))?;
            found.variants = vec![found.variants.swap_remove(at)];
            let checked = found.check().remove(0);
            let lang = args.option("--lang").unwrap_or("en");
            let texts = super::texts(lang, found.variants[0].entry);
            let report = found.offer(0, &checked, lang, &texts).map_err(wrong)?;
            write_file(path, &report.file(path, lang)?)?;
            for (r, h) in found.requirements.iter().zip(&checked.held).filter(|(_, h)| h.ok != Some(true)) {
                eprintln!("{}: {}", r.name, tr.tr(met_key(h.ok)));
            }
            judged(report.passed);
            eprintln!("{}", tr.tr_arg("cli-project-written", path));
            Ok(())
        }
        other => Err(Failure("cli-error-choice", format!("project {other} (new, add, status, history, check, offer)"))),
    }
}
