//! `bundle` and `rerun`: a result with all it was made from in one folder or zip, and the check that it comes out again.

use super::{Args, CHECK_FAILED, Failure, help, io, output, read, text_and_configs, write_file};
use sim_components::{catalog, provenance};
use sim_core::Translations;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::Ordering;
use toml::Value;

/// The options of a command that name a file or folder it writes, beside `--out`, `--write` and `--report`.
const WRITES: &[(&str, &[&str])] = &[
    ("analyze", &["--points", "--breakdown", "--budget"]),
    ("compare", &["--differences"]),
    ("identify", &["--overlay"]),
    ("learn", &["--table"]),
    ("measure", &["--plan"]),
    ("optimise", &["--pareto"]),
];
/// Commands that would write outside the bundle or run another one.
const NOT_BUNDLED: [&str; 4] = ["bundle", "rerun", "upgrade", "project"];
const RESULTS: &str = "../results/";
const OUTPUT: &str = "output.csv";
const MESSAGES: &str = "messages.txt";

fn wrong(text: String) -> Failure {
    Failure("cli-error-bundle", text)
}

fn writes(command: &str, option: &str) -> bool {
    ["--out", "--write", "--report"].contains(&option)
        || WRITES.iter().any(|(c, options)| *c == command && options.contains(&option))
}

/// A folder of its own for the run, removed with this value.
struct Workplace(PathBuf);

impl Workplace {
    fn new() -> Result<Self, Failure> {
        let path = (0..)
            .map(|n| std::env::temp_dir().join(format!("sim-cli-bundle-{}-{n}", std::process::id())))
            .find(|p| !p.exists())
            .expect("a free name");
        std::fs::create_dir(&path).map_err(io)?;
        let made = Self(path);
        ["files", "results"].iter().try_for_each(|d| std::fs::create_dir(made.0.join(d))).map_err(io)?;
        Ok(made)
    }

    /// Runs the command in `files`; its exit code.
    fn run(&self, words: &[String]) -> Result<i32, Failure> {
        let program = std::env::current_exe().map_err(io)?;
        let done =
            std::process::Command::new(program).args(words).current_dir(self.0.join("files")).output().map_err(io)?;
        let code = done.status.code().unwrap_or(2);
        if code > 1 {
            return Err(wrong(String::from_utf8_lossy(&done.stderr).trim().to_string()));
        }
        let results = self.0.join("results");
        std::fs::write(results.join(OUTPUT), &done.stdout).map_err(io)?;
        std::fs::write(results.join(MESSAGES), &done.stderr).map_err(io)?;
        Ok(code)
    }
}

impl Drop for Workplace {
    fn drop(&mut self) {
        std::fs::remove_dir_all(&self.0).ok();
    }
}

/// Every file below `root` with its path from there, in order.
fn below(root: &Path) -> Result<Vec<(String, Vec<u8>)>, Failure> {
    fn walk(root: &Path, at: &Path, out: &mut Vec<(String, Vec<u8>)>) -> std::io::Result<()> {
        for entry in std::fs::read_dir(at)? {
            let path = entry?.path();
            if path.is_dir() {
                walk(root, &path, out)?;
            } else {
                let name = path.strip_prefix(root).unwrap_or(&path).to_string_lossy().replace('\\', "/");
                out.push((name, std::fs::read(&path)?));
            }
        }
        Ok(())
    }
    let mut out = Vec::new();
    walk(root, root, &mut out).map_err(|e| wrong(format!("{}: {e}", root.display())))?;
    out.sort();
    Ok(out)
}

/// A path that stays below where it starts from.
fn stays(name: &str) -> bool {
    !name.starts_with(['/', '\\'])
        && Path::new(name).components().all(|c| matches!(c, Component::Normal(_) | Component::CurDir))
}

/// Whether a text, taken as a path, names something outside the folder it is read from.
fn climbs(text: &str) -> bool {
    Path::new(text).components().any(|c| !matches!(c, Component::Normal(_) | Component::CurDir))
}

/// The texts of a TOML or JSON file: one of them may name another file.
fn texts_in(path: &Path) -> Vec<String> {
    fn walk(value: &Value, out: &mut Vec<String>) {
        match value {
            Value::Table(t) => t.values().for_each(|v| walk(v, out)),
            Value::Array(a) => a.iter().for_each(|v| walk(v, out)),
            Value::String(s) => out.push(s.clone()),
            _ => {}
        }
    }
    let mut out = Vec::new();
    let text = std::fs::read_to_string(path).unwrap_or_default();
    let text = match path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase().as_str() {
        "toml" => text,
        "json" => sim_machines::json_to_toml(&text).unwrap_or_default(),
        _ => return out,
    };
    if let Ok(table) = text.parse::<toml::Table>() {
        walk(&Value::Table(table), &mut out);
    }
    out
}

/// Copies a file or folder to `to`, and the files it names, which lie beside it or where the command was given.
fn bring(from: &Path, to: &Path) -> Result<(), Failure> {
    if to.exists() {
        return Ok(());
    }
    let failed = |e: std::io::Error| wrong(format!("{}: {e}", from.display()));
    std::fs::create_dir_all(to.parent().unwrap_or(to)).map_err(failed)?;
    if from.is_dir() {
        std::fs::create_dir(to).map_err(failed)?;
        for entry in std::fs::read_dir(from).map_err(failed)? {
            let path = entry.map_err(failed)?.path();
            bring(&path, &to.join(path.file_name().unwrap_or_default()))?;
        }
        return Ok(());
    }
    std::fs::copy(from, to).map_err(failed)?;
    for name in texts_in(from) {
        let beside = from.parent().unwrap_or(Path::new("")).join(&name);
        let Some(found) = [beside, PathBuf::from(&name)].into_iter().find(|p| !name.is_empty() && p.is_file()) else {
            continue;
        };
        if !stays(&name) {
            return Err(wrong(format!("{}: {name}", from.display())));
        }
        bring(&found, &to.parent().unwrap_or(to).join(&name))?;
    }
    Ok(())
}

/// `bundle OUT COMMAND ...`: runs the command on copies of the files it names and keeps, in the folder or zip `OUT`,
/// those (`files`), what came out (`results`), the config as resolved, the catalogue's rows used and `bundle.toml` with
/// the program, the hashes, the assumptions and the command.
pub(super) fn bundle(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (Some(out), words) = (args.0.get(1), args.0.get(2..).unwrap_or_default()) else {
        return Err(Failure("cli-usage", String::new()));
    };
    let command = words.first().map_or("", String::as_str);
    if out.starts_with("--") || !help::COMMANDS.contains(&command) || NOT_BUNDLED.contains(&command) {
        return Err(Failure("cli-usage", String::new()));
    }
    let zipped = out.to_ascii_lowercase().ends_with(".zip");
    if !zipped && std::fs::read_dir(out).is_ok_and(|mut d| d.next().is_some()) {
        return Err(wrong(tr.tr_arg("cli-bundle-not-empty", out)));
    }
    let place = Workplace::new()?;
    let mut told: Vec<String> = Vec::new();
    for (i, word) in words.iter().enumerate() {
        let option = if i > 0 && words[i - 1].starts_with("--") { words[i - 1].as_str() } else { "" };
        let path = Path::new(word);
        let name = path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
        if writes(command, option) {
            told.push(format!("{RESULTS}{name}"));
        } else if i > 0 && !word.starts_with("--") && path.exists() && sim_machines::find(word).is_none() {
            let mut own = name.clone();
            for n in 2.. {
                if !place.0.join("files").join(&own).exists() {
                    break;
                }
                own = format!("{n}-{name}");
            }
            bring(path, &place.0.join("files").join(&own))?;
            told.push(own);
        } else {
            told.push(word.clone());
        }
    }
    let code = place.run(&told)?;

    let given = Args(words.to_vec());
    super::choose_catalogue(&given)?;
    // A command without one machine's config has none to keep.
    let of = text_and_configs(&given).ok();
    let made = of.as_ref().map(|(entry, text, _, named, cfg)| {
        let resolved = catalog::resolve(entry, cfg)?;
        let parts = catalog::parts_list(entry, named, &resolved)?;
        Ok::<_, Failure>((provenance::Provenance::of(entry, text, named, &resolved)?, resolved, parts))
    });
    let made = made.transpose()?;
    let mut table = provenance::table(made.as_ref().map(|m| &m.0), &told);
    table.insert("exit_code".into(), Value::Integer(code.into()));
    let keep = |name: &str, bytes: &[u8]| {
        let to = place.0.join(name);
        std::fs::create_dir_all(to.parent().unwrap_or(&place.0)).and_then(|()| std::fs::write(to, bytes)).map_err(io)
    };
    keep("bundle.toml", table.to_string().as_bytes())?;
    if let Some((_, resolved, parts)) = &made {
        keep("config.toml", resolved.to_text()?.as_bytes())?;
        for (name, rows) in catalog::used_rows(parts) {
            keep(&format!("catalogue/{name}"), rows.as_bytes())?;
        }
    }
    let files = below(&place.0)?;
    if zipped {
        write_file(out, &sim_fmi::zip(&files))?;
    } else {
        for (name, bytes) in &files {
            let to = Path::new(out).join(name);
            std::fs::create_dir_all(to.parent().unwrap_or(Path::new(out)))
                .and_then(|()| std::fs::write(&to, bytes))
                .map_err(|e| wrong(format!("{}: {e}", to.display())))?;
        }
    }
    eprintln!("{}", tr.tr_arg("cli-bundle-written", out));
    Ok(())
}

/// How far two results are apart: how many of their words differ, and the largest relative difference of two numbers
/// (infinite where a word is none, or where one has more words).
fn apart(old: &[u8], new: &[u8]) -> (usize, f64) {
    let words = |bytes: &[u8]| -> Vec<String> {
        let text = String::from_utf8_lossy(bytes).into_owned();
        text.split([',', ' ', '\n', '\r', '\t', '"']).filter(|w| !w.is_empty()).map(str::to_string).collect()
    };
    let (old, new) = (words(old), words(new));
    let (mut count, mut largest) = (old.len().abs_diff(new.len()), 0.0_f64);
    if count > 0 {
        largest = f64::INFINITY;
    }
    for (a, b) in old.iter().zip(&new).filter(|(a, b)| a != b) {
        count += 1;
        let share = match (a.parse::<f64>(), b.parse::<f64>()) {
            (Ok(a), Ok(b)) if a.is_finite() && b.is_finite() => (a - b).abs() / a.abs().max(b.abs()),
            _ => f64::INFINITY,
        };
        largest = largest.max(share);
    }
    (count, largest)
}

/// Whether a word of a bundle's command leaves the bundle: such a file may come from someone else, and running it must
/// neither read nor write what lies elsewhere.
fn leaves(word: &str) -> bool {
    let own = word.strip_prefix(RESULTS).is_some_and(stays);
    !own && word.split(['=', '"', ',', '[', ']', ' ']).any(|piece| !stays(piece))
}

/// `rerun BUNDLE`: runs the command of a bundle again with the files in it, and says of each result whether it is the
/// same: `file,result,values_different,largest_relative_difference`; exit code 1 where one is not. A different commit,
/// catalogue or config is said on the error stream.
pub(super) fn rerun(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let files = if Path::new(path).is_dir() {
        below(Path::new(path))?
    } else {
        let bytes = std::fs::read(path).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))?;
        sim_fmi::unzip(&bytes).ok_or_else(|| wrong(tr.tr_arg("cli-rerun-not-zip", path)))?
    };
    let place = Workplace::new()?;
    for (name, bytes) in files.iter().filter(|(name, _)| name == "bundle.toml" || name.starts_with("files/")) {
        if !stays(name) {
            return Err(wrong(name.clone()));
        }
        let to = place.0.join(name);
        std::fs::create_dir_all(to.parent().unwrap_or(&place.0))
            .and_then(|()| std::fs::write(&to, bytes))
            .map_err(io)?;
        if let Some(outside) = texts_in(&to).iter().find(|t| name != "bundle.toml" && climbs(t)) {
            return Err(wrong(format!("{name}: {outside}")));
        }
    }
    let text = read(&place.0.join("bundle.toml").to_string_lossy())?;
    let table: toml::Table = text.parse().map_err(|e: toml::de::Error| wrong(format!("bundle.toml: {e}")))?;
    let words: Vec<String> = table
        .get("command")
        .and_then(Value::as_array)
        .and_then(|a| a.iter().map(|w| w.as_str().map(str::to_string)).collect())
        .ok_or_else(|| wrong("bundle.toml: command".into()))?;
    let command = words.first().map_or("", String::as_str);
    if !help::COMMANDS.contains(&command) || NOT_BUNDLED.contains(&command) {
        return Err(wrong(format!("bundle.toml: command {command}")));
    }
    if let Some(word) = words.iter().find(|w| leaves(w)) {
        return Err(wrong(format!("bundle.toml: command {word}")));
    }
    let code = place.run(&words)?;

    let was = |key: &str| table.get(key).map_or(String::new(), |v| v.as_str().map_or(v.to_string(), str::to_string));
    let (commit, modified) = provenance::commit();
    for (key, now) in [
        ("version", provenance::VERSION.to_string()),
        ("commit", commit.to_string()),
        ("modified", modified.to_string()),
        ("catalogue_sha256", provenance::catalog_hash().to_string()),
    ] {
        // The run chose the catalogue its command names; this process has the program's own.
        let other_catalogue = key == "catalogue_sha256" && words.iter().any(|w| w.starts_with("--catalog"));
        if was(key) != now && !other_catalogue {
            eprintln!("{}", tr.tr_arg("cli-rerun-other", &format!("{key}: {} -> {now}", was(key))));
        }
    }
    let again = below(&place.0.join("results"))?;
    let mut out = output(args, "--out")?;
    writeln!(out, "file,result,values_different,largest_relative_difference").map_err(io)?;
    let mut same = table.get("exit_code").and_then(Value::as_integer) == Some(code.into());
    let kept: Vec<(&str, &Vec<u8>)> =
        files.iter().filter_map(|(name, bytes)| Some((name.strip_prefix("results/")?, bytes))).collect();
    for (name, old) in kept.iter().filter(|(name, _)| *name != MESSAGES) {
        let new = again.iter().find(|(n, _)| n == name).map_or(&[][..], |(_, bytes)| bytes);
        // Reports, and the file beside a result, carry the day they were made on.
        let dated = [".html", ".pdf", ".source.toml"].iter().any(|end| name.to_ascii_lowercase().ends_with(end));
        let (count, largest) = apart(old, new);
        let result = match (dated, count) {
            (true, _) if new.is_empty() => "missing",
            (true, _) => "not-compared",
            (false, 0) => "same",
            (false, _) => "different",
        };
        same &= ["same", "not-compared"].contains(&result);
        let figures = if dated { ",".to_string() } else { format!("{count},{largest:.3e}") };
        writeln!(out, "{name},{result},{figures}").map_err(io)?;
    }
    out.flush().map_err(io)?;
    eprintln!("{}", tr.tr(if same { "cli-rerun-same" } else { "cli-rerun-different" }));
    if !same {
        CHECK_FAILED.store(true, Ordering::Relaxed);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: of "a,1.0,2.0" and "a,1.0,2.5" one word differs, by 0.5/2.5 = 0.2; a word more is no number apart.
    #[test]
    fn two_results_are_compared_number_by_number() {
        assert_eq!(apart(b"a,1.0,2.0\n", b"a,1.0,2.0\r\n"), (0, 0.0));
        assert_eq!(apart(b"a,1.0,2.0\n", b"a,1.0,2.5\n"), (1, 0.2));
        assert_eq!(apart(b"a,1.0\n", b"a,1.0,2.5\n"), (1, f64::INFINITY));
        assert_eq!(apart(b"ok,1.0\n", b"FAIL,1.0\n"), (1, f64::INFINITY));
    }

    #[test]
    fn a_bundle_may_not_reach_out_of_itself() {
        for word in
            ["/etc/passwd", "../../x", r"\\host\share", "a=/x", "program.file=\"//host/x\"", "../results/../../x"]
        {
            assert!(leaves(word), "{word}");
        }
        assert!(
            climbs("../x.csv") && climbs("/x") && climbs("a/../../x") && !climbs("a/x.csv") && !climbs("1FK2104-5AK")
        );
        for word in ["verdicts", "--set", "payload.mass_kg=2.5", "../results/a.csv", "configs/a.toml", "x=[1, 2]"] {
            assert!(!leaves(word), "{word}");
        }
    }
}
