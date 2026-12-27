//! `bundle` and `rerun`: a result with all it was made from in one folder or zip, and the check that it comes out again.

use super::{Args, CHECK_FAILED, Failure, help, io, output, text_and_configs, write_file};
use sim_components::{catalog, provenance};
use sim_core::config::{assigned_files, named_files};
use sim_core::{ConfigError, Translations, files};
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::Ordering;
use toml::Value;

/// The options of a command that name a file or folder it writes, beside `--out`, `--write` and `--report`.
const WRITES: &[(&str, &[&str])] = &[
    ("analyze", &["--points", "--breakdown", "--budget", "--balance"]),
    ("compare", &["--differences"]),
    ("faults", &["--dataset"]),
    ("identify", &["--overlay"]),
    ("learn", &["--table"]),
    ("measure", &["--plan"]),
    ("optimise", &["--pareto"]),
    ("run", &["--channels", "--errors"]),
    ("verdicts", &["--evidence"]),
    ("search", &["--alternatives"]),
    ("why", &["--responses"]),
];
/// Commands that would write outside the bundle or run another one.
fn allowed(words: &[String]) -> bool {
    match words.first().map(String::as_str) {
        Some("project") => matches!(words.get(1).map(String::as_str), Some("check" | "history" | "offer")),
        Some("bundle" | "rerun" | "upgrade") | None => false,
        Some(command) => help::COMMANDS.contains(&command),
    }
}

pub(super) const EPOCH: &str = "KINEMATICS_SIM_BUNDLE_EPOCH";
/// The environment variable with the folder a run may not leave (`sim_core::files::confine`). Not an option: the words of
/// a bundle's command could then say something about it.
pub(super) const CONFINED: &str = "KINEMATICS_SIM_CONFINED";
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

    /// Runs the command in `files`, held to this folder; its exit code.
    fn run(&self, words: &[String], epoch: Option<i64>) -> Result<i32, Failure> {
        let program = std::env::current_exe().map_err(io)?;
        let mut command = std::process::Command::new(program);
        command.args(words).current_dir(self.0.join("files")).env(CONFINED, &self.0);
        command.env_remove(EPOCH);
        if let Some(epoch) = epoch {
            command.env(EPOCH, epoch.to_string());
        }
        let done = command.output().map_err(io)?;
        let code = done.status.code().unwrap_or(2);
        // 1 is a check that fails; a run that crashed ends with a number of the system's, below zero on Windows.
        if !(0..=1).contains(&code) {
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

/// Every file below `root` with its path from there, in order. A link is refused: the folder may be someone else's, and
/// what it points to would be read and shown.
fn below(root: &Path, tr: &Translations) -> Result<Vec<(String, Vec<u8>)>, Failure> {
    fn walk(root: &Path, at: &Path, out: &mut Vec<(String, Vec<u8>)>) -> std::io::Result<Option<PathBuf>> {
        for entry in std::fs::read_dir(at)? {
            let entry = entry?;
            let (path, kind) = (entry.path(), entry.file_type()?);
            if kind.is_dir() {
                if let Some(link) = walk(root, &path, out)? {
                    return Ok(Some(link));
                }
            } else if kind.is_file() {
                let name = path.strip_prefix(root).unwrap_or(&path).to_string_lossy().replace('\\', "/");
                out.push((name, sim_core::files::read(&path)?));
            } else {
                return Ok(Some(path));
            }
        }
        Ok(None)
    }
    let mut out = Vec::new();
    match walk(root, root, &mut out) {
        Ok(None) => {}
        Ok(Some(link)) => return Err(wrong(format!("{}: {}", link.display(), tr.tr("cli-bundle-link")))),
        Err(e) => return Err(wrong(format!("{}: {e}", root.display()))),
    }
    out.sort();
    Ok(out)
}

/// Whether a text, taken as a path, may lead out of the folder it is read from. This only says early and clearly what is
/// wrong with a bundle; what holds the run in its folder is `sim_core::files::confine`.
fn climbs(text: &str) -> bool {
    text.starts_with(['/', '\\'])
        || Path::new(text).components().any(|c| !matches!(c, Component::Normal(_) | Component::CurDir))
}

/// The table in a TOML or JSON file, `None` for any other file. One that cannot be read here is refused: what it names
/// would go unseen.
fn table_in(path: &Path, name: &str) -> Result<Option<toml::Table>, Failure> {
    let ends = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if !["toml", "json"].contains(&ends.as_str()) {
        return Ok(None);
    }
    let text = sim_core::files::read_to_string(path).map_err(|e| wrong(format!("{name}: {e}")))?;
    let text = if ends == "json" { sim_machines::json_to_toml(&text) } else { Ok(text) };
    let table = text.and_then(|text| text.parse().map_err(|e: toml::de::Error| ConfigError::Parse(e.to_string())));
    table.map(Some).map_err(|e| wrong(format!("{name}: {}", e.detail())))
}

/// The files a table names in a setting (`named_files`), of which one leads out of its folder.
fn way_out(table: &toml::Table) -> Option<String> {
    named_files(table, true).into_iter().map(|(_, name)| name).find(|name| climbs(name))
}

/// Copies a file or folder to `to`, and the files it names, which lie beside it or where the command was given. Each is
/// said: a config from someone else may name a file that is not meant to be passed on.
fn bring(from: &Path, to: &Path, tr: &Translations) -> Result<(), Failure> {
    fn texts(value: &Value, out: &mut Vec<String>) {
        match value {
            Value::Table(t) => t.values().for_each(|v| texts(v, out)),
            Value::Array(a) => a.iter().for_each(|v| texts(v, out)),
            Value::String(s) => out.push(s.clone()),
            _ => {}
        }
    }
    if to.exists() {
        return Ok(());
    }
    let shown = from.display().to_string();
    let failed = |e: std::io::Error| wrong(format!("{shown}: {e}"));
    std::fs::create_dir_all(to.parent().unwrap_or(to)).map_err(failed)?;
    if from.is_dir() {
        std::fs::create_dir(to).map_err(failed)?;
        for entry in std::fs::read_dir(from).map_err(failed)? {
            let entry = entry.map_err(failed)?;
            if entry.file_type().map_err(failed)?.is_symlink() {
                return Err(wrong(format!("{}: {}", entry.path().display(), tr.tr("cli-bundle-link"))));
            }
            bring(&entry.path(), &to.join(entry.file_name()), tr)?;
        }
        return Ok(());
    }
    std::fs::copy(from, to).map_err(failed)?;
    eprintln!("{}", tr.tr_arg("cli-bundle-took", &shown));
    let Some(table) = table_in(from, &shown)? else { return Ok(()) };
    if let Some(name) = way_out(&table) {
        return Err(wrong(format!("{shown}: {name}")));
    }
    let mut names: Vec<String> = named_files(&table, true).into_iter().map(|(_, name)| name).collect();
    texts(&Value::Table(table), &mut names);
    // Any other text that leads out is no file for the run either; it is not even looked for (`files::within`).
    for name in names.iter().filter(|name| !name.is_empty() && !climbs(name)) {
        let near = [from.parent().unwrap_or(Path::new("")), Path::new("")];
        let found =
            near.iter().filter_map(|base| files::within(base, base, Path::new(name)).ok()).find(|p| p.is_file());
        if let Some(found) = found {
            bring(&found, &to.parent().unwrap_or(to).join(name), tr)?;
        }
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
    if out.starts_with("--") || !allowed(words) {
        return Err(Failure("cli-usage", String::new()));
    }
    let zipped = out.to_ascii_lowercase().ends_with(".zip");
    if !zipped && std::fs::read_dir(out).is_ok_and(|mut d| d.next().is_some()) {
        return Err(wrong(tr.tr_arg("cli-bundle-not-empty", out)));
    }
    let place = Workplace::new()?;
    let mut told: Vec<String> = Vec::new();
    let mut reserved = std::collections::BTreeSet::from([OUTPUT.to_string(), MESSAGES.to_string()]);
    for (i, word) in words.iter().enumerate() {
        let option = if i > 0 && words[i - 1].starts_with("--") { words[i - 1].as_str() } else { "" };
        let path = Path::new(word);
        let name = path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
        if writes(command, option) {
            let mut target = name.clone();
            for n in 2.. {
                let key = target.to_lowercase();
                let side = format!("{key}.source.toml");
                if !reserved.contains(&key) && !reserved.contains(&side) {
                    reserved.extend([key, side]);
                    break;
                }
                target = format!("{n}-{name}");
            }
            told.push(format!("{RESULTS}{target}"));
        } else if i > 0 && !word.starts_with("--") && path.exists() && sim_machines::find(word).is_none() {
            let mut own = name.clone();
            for n in 2.. {
                if !place.0.join("files").join(&own).exists() {
                    break;
                }
                own = format!("{n}-{name}");
            }
            bring(path, &place.0.join("files").join(&own), tr)?;
            told.push(own);
        } else {
            told.push(word.clone());
        }
    }
    let epoch = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_secs() as i64;
    let inputs = below(&place.0.join("files"), tr)?
        .into_iter()
        .map(|(name, bytes)| (name, Value::from(provenance::sha256([bytes.as_slice()]))))
        .collect();
    let code = place.run(&told, Some(epoch))?;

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
    table.insert("epoch_s".into(), epoch.into());
    table.insert("input_sha256".into(), Value::Table(inputs));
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
    let files = below(&place.0, tr)?;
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
    // Preserve empty fields, quoting and record boundaries. A token
    // comparison is useful for the size of a change, never for equality.
    fn normalized(bytes: &[u8]) -> impl Iterator<Item = u8> + '_ {
        bytes.iter().enumerate().filter_map(|(i, &b)| (b != b'\r' || bytes.get(i + 1) != Some(&b'\n')).then_some(b))
    }
    if normalized(old).eq(normalized(new)) {
        return (0, 0.);
    }
    let (old, new) = (words(old), words(new));
    let (mut count, mut largest) = (old.len().abs_diff(new.len()), 0.0_f64);
    if count > 0 {
        largest = f64::INFINITY;
    }
    for (a, b) in old.iter().zip(&new).filter(|(a, b)| a != b) {
        count += 1;
        let share = match (a.parse::<f64>(), b.parse::<f64>()) {
            (Ok(a), Ok(b)) if a == b => 0.,
            (Ok(a), Ok(b)) if a.is_finite() && b.is_finite() => (a - b).abs() / a.abs().max(b.abs()),
            _ => f64::INFINITY,
        };
        largest = largest.max(share);
    }
    if count == 0 { (1, f64::INFINITY) } else { (count, largest) }
}

/// Whether a word of a bundle's command leaves the bundle, itself or by the file it assigns to a setting: an early word
/// on it, as `climbs`.
fn leaves(word: &str) -> bool {
    let own = word.strip_prefix(RESULTS).is_some_and(|name| !climbs(name));
    let value = word.split_once('=').map_or("", |(_, value)| value.trim());
    // A word may be a list (`compare a,b`), each piece of it a name.
    let piece = word.split(',').any(|piece| climbs(piece.trim()));
    !own && (piece || climbs(word) || climbs(value) || assigned_files(word).iter().any(|(_, name)| climbs(name)))
}

/// `rerun BUNDLE`: runs the command of a bundle again with the files in it, which opens nothing outside them, and says of each result whether it is the
/// same: `file,result,values_different,largest_relative_difference`; exit code 1 where one is not. A different commit,
/// catalogue or config is said on the error stream.
pub(super) fn rerun(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let files = if Path::new(path).is_dir() {
        below(Path::new(path), tr)?
    } else {
        let bytes = sim_core::files::read(path).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))?;
        sim_fmi::unzip(&bytes).ok_or_else(|| wrong(tr.tr_arg("cli-rerun-not-zip", path)))?
    };
    let place = Workplace::new()?;
    for (name, bytes) in files.iter().filter(|(name, _)| name == "bundle.toml" || name.starts_with("files/")) {
        if climbs(name) {
            return Err(wrong(name.clone()));
        }
        let to = place.0.join(name);
        std::fs::create_dir_all(to.parent().unwrap_or(&place.0))
            .and_then(|()| std::fs::write(&to, bytes))
            .map_err(io)?;
        if name != "bundle.toml"
            && let Some(outside) = table_in(&to, name)?.as_ref().and_then(way_out)
        {
            return Err(wrong(format!("{name}: {outside}")));
        }
    }
    let table = table_in(&place.0.join("bundle.toml"), "bundle.toml")?.unwrap_or_default();
    let words: Vec<String> = table
        .get("command")
        .and_then(Value::as_array)
        .and_then(|a| a.iter().map(|w| w.as_str().map(str::to_string)).collect())
        .ok_or_else(|| wrong("bundle.toml: command".into()))?;
    let command = words.first().map_or("", String::as_str);
    if !allowed(&words) {
        return Err(wrong(format!("bundle.toml: command {command}")));
    }
    if let Some(word) = words.iter().find(|w| leaves(w)) {
        return Err(wrong(format!("bundle.toml: command {word}")));
    }
    if let Some(expected) = table.get("input_sha256") {
        let inputs = below(&place.0.join("files"), tr)?
            .into_iter()
            .map(|(name, bytes)| (name, Value::from(provenance::sha256([bytes.as_slice()]))))
            .collect();
        if expected != &Value::Table(inputs) {
            return Err(wrong("bundle.toml: input_sha256".into()));
        }
    }
    let epoch = table
        .get("epoch_s")
        .map(|v| {
            v.as_integer()
                .filter(|n| (1..=253402300799).contains(n))
                .ok_or_else(|| wrong("bundle.toml: epoch_s".into()))
        })
        .transpose()?;
    let code = place.run(&words, epoch)?;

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
    let again = below(&place.0.join("results"), tr)?;
    let mut out = output(args, "--out")?;
    writeln!(out, "file,result,values_different,largest_relative_difference").map_err(io)?;
    let mut same = table.get("exit_code").and_then(Value::as_integer) == Some(code.into());
    let kept: Vec<(&str, &Vec<u8>)> =
        files.iter().filter_map(|(name, bytes)| Some((name.strip_prefix("results/")?, bytes))).collect();
    for (name, old) in kept.iter().filter(|(name, _)| *name != MESSAGES) {
        let Some((_, new)) = again.iter().find(|(n, _)| n == name) else {
            same = false;
            writeln!(out, "{name},missing,,").map_err(io)?;
            continue;
        };
        let new = new.as_slice();
        // Reports, and the file beside a result, carry the day they were made on.
        let dated = epoch.is_none()
            && [".html", ".htm", ".pdf", ".source.toml"].iter().any(|end| name.to_ascii_lowercase().ends_with(end));
        let (count, largest) = if new == old.as_slice() {
            (0, 0.0)
        } else if std::str::from_utf8(old).is_err() || std::str::from_utf8(new).is_err() {
            (1, f64::INFINITY)
        } else {
            apart(old, new)
        };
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
    for (name, _) in &again {
        if name != MESSAGES && !kept.iter().any(|(n, _)| name == n) {
            same = false;
            writeln!(out, "{name},unexpected,,").map_err(io)?;
        }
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
        assert_eq!(apart(b"a,,3\n", b"a,3,\n"), (1, f64::INFINITY));
        assert_eq!(apart(b"1,2\n3,4", b"1,2,3,4"), (1, f64::INFINITY));
        assert_eq!(apart(b"ok,1.0\n", b"FAIL,1.0\n"), (1, f64::INFINITY));
    }

    #[test]
    fn a_bundle_may_not_reach_out_of_itself() {
        for word in [
            "/etc/passwd",
            "../../x",
            r"\\host.invalid\share",
            "a=/x",
            "a.b_file=\"//host.invalid/x\"",
            "../results/../../x",
            "a.b_file='../../x'",
            "a={b_file='../x'}",
            "a.b_file\t=\t'../x'",
            "a.b_file=[\n'../x']",
            "a.b_file=['../x']",
            r"x,\\host.invalid\share",
            "x, ../y",
        ] {
            assert!(leaves(word), "{word}");
        }
        assert!(climbs("../x.csv") && climbs("/x") && climbs("a/../../x"));
        assert!(!climbs("a/x.csv") && !climbs("1FK2104-5AK"));
        for word in
            ["verdicts", "--set", "payload.mass_kg=2.5", "../results/a.csv", "configs/a.toml", "x=[1, 2]", "a,b"]
        {
            assert!(!leaves(word), "{word}");
        }
    }
}
