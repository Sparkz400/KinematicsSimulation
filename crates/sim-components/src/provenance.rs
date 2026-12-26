//! What a result was made with, so that it can be traced and made again: the program's version and commit, the config
//! it ran (as a hash of every value, the catalogue's parts put in), the catalogue, the files the config names, and what
//! was assumed. Reports show it, the command line writes it beside a result, Python and MCP give it with theirs.

use crate::catalog;
use crate::marks::{Origins, Source};
use crate::report::Block;
use sha2::{Digest, Sha256};
use sim_core::{Config, ConfigError, MachineEntry, Translations, files};
use std::io::Read;
use std::path::Path;
use std::sync::OnceLock;
use toml::{Table, Value};

static BUILT: OnceLock<(Option<&str>, bool)> = OnceLock::new();

/// Digital twin handoff. Index 0 is time, implicit in FMI 2 and explicit
/// in FMI 3. The other indices are both CSV positions and value references.
/// Translation keys keep the interface independent of the display language.
pub fn channels(
    entry: &MachineEntry,
    cfg: &Config,
    signals: &[sim_core::SignalInfo],
    dt: f64,
    every: u64,
) -> Result<Table, ConfigError> {
    let mut out = Table::new();
    let sample = dt * every as f64;
    let invalid = || ConfigError::Invalid("signal".into());
    if !sample.is_finite()
        || sample <= 0.0
        || every > i64::MAX as u64
        || signals.first().is_none_or(|s| s.id != "time" || s.unit != "s")
    {
        return Err(invalid());
    }
    out.insert("format".into(), Value::String("kinematics-signals-v1".into()));
    out.insert("machine".into(), Value::String(entry.id.to_string()));
    out.insert("config_sha256".into(), Value::String(config_hash(cfg)));
    out.insert("step_s".into(), Value::Float(dt));
    out.insert("stride".into(), Value::Integer(every as i64));
    out.insert("period_s".into(), Value::Float(sample));
    let mut seen = std::collections::BTreeSet::new();
    let mut rows = Vec::with_capacity(signals.len());
    for (i, s) in signals.iter().enumerate() {
        if s.id.is_empty() || !seen.insert(&s.id) {
            return Err(invalid());
        }
        let mut row = Table::new();
        row.insert("column".into(), Value::Integer(i as i64));
        row.insert("id".into(), Value::String(s.id.clone()));
        row.insert("unit".into(), Value::String(s.unit.clone()));
        row.insert("owner_key".into(), Value::String(s.owner_key.clone()));
        row.insert("quantity_key".into(), Value::String(s.quantity_key.clone()));
        rows.push(Value::Table(row));
    }
    out.insert("signal".into(), Value::Array(rows));
    Ok(out)
}

/// A front end says once at its start which source it was built from (`sim_build`): the commit, and whether the source
/// had been changed since.
pub fn built_from(commit: Option<&'static str>, modified: bool) {
    BUILT.set((commit, modified)).ok();
}

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// The commit's hash, "" for a build without git; whether the source had been changed since.
pub fn commit() -> (&'static str, bool) {
    let (commit, modified) = BUILT.get().copied().unwrap_or((None, false));
    (commit.unwrap_or(""), modified)
}

/// "1.2.0 (commit 811ccc2658…, modified)", for a version line and a report.
pub fn build_text(tr: &Translations) -> String {
    let said = match commit() {
        ("", _) => tr.tr("build-without-git").to_string(),
        (commit, false) => tr.tr_arg("build-commit", commit),
        (commit, true) => tr.tr_arg("build-commit-modified", commit),
    };
    format!("{VERSION} ({said})")
}

/// The SHA-256 of `parts` one after the other, as hexadecimal digits.
pub fn sha256<'a>(parts: impl IntoIterator<Item = &'a [u8]>) -> String {
    let mut hash = Sha256::new();
    parts.into_iter().for_each(|p| hash.update(p));
    hash.finalize().iter().map(|b| format!("{b:02x}")).collect()
}

/// The largest file that is hashed: far above any URDF or cam table, and no wait for one that is something else.
const LARGEST_HASHED: u64 = 100_000_000;

/// The hash of a file the config names, or why there is none (`provenance-<reason>`). Only a regular file is opened: a
/// device or a pipe may never end.
fn file_hash(name: &str, largest: u64) -> Result<String, &'static str> {
    let unread = |_| "unreadable";
    let path = files::place(Path::new(name)).map_err(unread)?;
    if !std::fs::metadata(&path).map_err(unread)?.is_file() {
        return Err("not-a-file");
    }
    let mut bytes = Vec::new();
    // Counted as it is read: the length a file states may be wrong or grow.
    std::fs::File::open(&path).and_then(|f| f.take(largest + 1).read_to_end(&mut bytes)).map_err(unread)?;
    if bytes.len() as u64 > largest { Err("too-large") } else { Ok(sha256([bytes.as_slice()])) }
}

/// Every value of the config as "path = value", lists' values by their place, in the order of the paths: the same for
/// two files that say the same, whatever their layout, comments and order.
pub fn canonical(cfg: &Config) -> Vec<(String, Value)> {
    canonical_table(cfg.table())
}

fn canonical_table(table: &Table) -> Vec<(String, Value)> {
    fn walk(path: String, value: &Value, out: &mut Vec<(String, Value)>) {
        match value {
            Value::Table(t) => t.iter().for_each(|(key, v)| walk(format!("{path}.{key}"), v, out)),
            Value::Array(a) => a.iter().enumerate().for_each(|(i, v)| walk(format!("{path}[{i}]"), v, out)),
            v => out.push((path.trim_start_matches('.').to_string(), v.clone())),
        }
    }
    let mut out = Vec::new();
    walk(String::new(), &Value::Table(table.clone()), &mut out);
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// A path of `canonical` without the places in its lists: a list has one mark for all of it (`report::sources`).
pub fn marked_path(path: &str) -> String {
    path.split('[').map(|part| part.split_once(']').map_or(part, |(_, rest)| rest)).collect()
}

/// One declared scalar. Never collapse a vector, table of poses or bounds
/// into its first number. The tag is shared where the file marks a list.
#[derive(Debug)]
pub struct Input {
    pub path: String,
    pub value: Value,
    pub source: Source,
    pub bounds: Option<[f64; 2]>,
}

impl Input {
    /// A declared interval describes uncertainty, not the physical limits of a model.
    pub fn coverage(&self) -> &'static str {
        if self.value.is_bool() {
            return "switch";
        }
        if self.path.starts_with("bounds.") {
            return "bound";
        }
        let x = self.value.as_float().or_else(|| self.value.as_integer().map(|n| n as f64));
        match (x, self.bounds) {
            (Some(x), _) if !x.is_finite() => "invalid",
            (Some(x), Some([lo, hi])) if lo.is_finite() && hi.is_finite() && lo <= hi => {
                if (lo..=hi).contains(&x) {
                    "inside"
                } else {
                    "outside"
                }
            }
            (_, Some(_)) => "invalid",
            _ if self.source.uncertain() => "unbounded",
            _ => "unspecified",
        }
    }
}

/// Declared values for an unmodified file (without a catalogue) or the
/// actual, resolved inputs of a run with the overrides applied.
pub fn inventory(text: &str, cfg: &Table, origins: Option<&Origins>) -> Vec<Input> {
    let tags = crate::report::sources(text);
    canonical_table(cfg)
        .into_iter()
        .filter_map(|(path, value)| {
            if !(value.is_integer() || value.is_float() || value.is_bool()) || path == "format_version" {
                return None;
            }
            let key = marked_path(&path);
            let source = if let Some(origins) = origins {
                let outer = path.split('[').next().unwrap();
                if origins.source(outer) == Source::Set { Source::Set } else { origins.source(&key) }
            } else {
                crate::report::mark(&tags, &key).map_or(Source::NotStated, |t| Source::of_tag(t))
            };
            let bounds = (!path.starts_with("bounds.") && !path.contains('['))
                .then(|| {
                    let v = path.split('.').try_fold(cfg.get("bounds")?, |v, k| v.get(k))?;
                    let number =
                        |x: &Value| x.as_float().or_else(|| x.as_integer().map(|n| n as f64)).unwrap_or(f64::NAN);
                    Some(match v.as_array().map(Vec::as_slice) {
                        Some([a, b]) => [number(a), number(b)],
                        _ => [f64::NAN; 2],
                    })
                })
                .flatten();
            Some(Input { path, value, source, bounds })
        })
        .collect()
}

/// Compare authored inputs with the reference before building a
/// machine. This still works when several missing fields prevent a build.
/// Do not infer the required length of a user-defined trajectory.
pub fn omissions(reference: &Config, supplied: &Config) -> Vec<String> {
    fn walk(path: &str, want: &Value, given: Option<&Value>, out: &mut Vec<String>) {
        match want {
            Value::Table(t) => {
                for (k, v) in t {
                    walk(&format!("{path}.{k}"), v, given.and_then(|g| g.get(k)), out);
                }
            }
            Value::Array(a) if !a.is_empty() => {
                if let Some(items) = given.and_then(Value::as_array) {
                    for (i, item) in items.iter().enumerate() {
                        walk(&format!("{path}[{i}]"), a.get(i).unwrap_or(&a[0]), Some(item), out);
                    }
                    if a.iter().all(|v| v.is_float() || v.is_integer() || v.is_array()) {
                        for i in items.len()..a.len() {
                            out.push(format!("{path}[{i}]"));
                        }
                    }
                } else {
                    out.push(path.to_string());
                }
            }
            Value::Float(_) | Value::Integer(_)
                if !given.is_some_and(|v| v.is_integer() || v.as_float().is_some_and(f64::is_finite)) =>
            {
                out.push(path.to_string())
            }
            _ => {}
        }
    }
    let mut out = vec![];
    for (key, value) in reference.table() {
        if !matches!(key.as_str(), "bounds" | "format_version") {
            walk(key, value, supplied.table().get(key), &mut out);
        }
    }
    out
}

/// The hash of a config's values (`canonical`).
pub fn config_hash(cfg: &Config) -> String {
    let text: String = canonical(cfg).iter().map(|(path, value)| format!("{path} = {value}\n")).collect();
    sha256([text.as_bytes()])
}

/// The hash of the catalogue in use (`catalog::use_directories`), the company's own rows in it.
pub fn catalog_hash() -> &'static str {
    static HASH: OnceLock<String> = OnceLock::new();
    HASH.get_or_init(|| {
        let mut tables: Vec<(&str, String)> =
            catalog::texts().map(|(name, text)| (name, text.replace('\r', ""))).collect();
        tables.sort_unstable();
        sha256(tables.iter().flat_map(|(name, text)| [name.as_bytes(), text.as_bytes()]))
    })
}

#[derive(Debug, Clone, PartialEq)]
pub struct Provenance {
    pub machine: String,
    pub config_sha256: String,
    /// The files the config names: the key, the name and the hash of what is in it, or why there is none (`file_hash`).
    pub files: Vec<(String, String, Result<String, &'static str>)>,
    /// How many of the config's numbers have which source, the surest first.
    pub counts: Vec<(Source, usize)>,
    /// The values that rest on an estimate or a placeholder, with which of the two: path, value, source.
    pub assumed: Vec<(String, String, Source)>,
    /// The values of which the config does not say where they are from.
    pub not_stated: Vec<String>,
    /// The effects that were switched off (`effects.<name>`).
    pub effects_off: Vec<String>,
}

impl Provenance {
    /// Of a run with `resolved` (`catalog::resolve`), from the file `text` and the config `named` with the parts named
    /// for the run (`marks::Origins`).
    pub fn of(entry: &MachineEntry, text: &str, named: &Config, resolved: &Config) -> Result<Self, ConfigError> {
        let origins = Origins::new(entry, text, named, resolved)?;
        let mut out = Provenance {
            machine: entry.id.to_string(),
            config_sha256: config_hash(resolved),
            files: Vec::new(),
            counts: Vec::new(),
            assumed: Vec::new(),
            not_stated: Vec::new(),
            effects_off: Vec::new(),
        };
        for (key, name) in resolved.named_files() {
            let hash = file_hash(&name, LARGEST_HASHED);
            out.files.push((key, name, hash));
        }
        let mut seen = std::collections::BTreeSet::new();
        let mut counts = std::collections::BTreeMap::new();
        for (path, value) in canonical(resolved) {
            let list = path.split('[').next().unwrap_or_default().to_string();
            let path = marked_path(&path);
            if let Some(effect) = path.strip_prefix("effects.") {
                if value == Value::Boolean(false) {
                    out.effects_off.push(effect.to_string());
                }
                continue;
            }
            let words = value.is_str() || value.is_bool() || path == "format_version" || path.starts_with("bounds.");
            if words || !seen.insert(path.clone()) {
                continue;
            }
            // A list of tables is set as a whole.
            let source = if origins.source(&list) == Source::Set { Source::Set } else { origins.source(&path) };
            *counts.entry(source).or_insert(0) += 1;
            match source {
                source @ (Source::Estimate | Source::Placeholder) => {
                    let value = resolved.get(&path).unwrap_or(&value).to_string();
                    out.assumed.push((path, value, source));
                }
                Source::NotStated => out.not_stated.push(path),
                _ => {}
            }
        }
        out.counts = counts.into_iter().collect();
        Ok(out)
    }

    /// "catalogue 41, derived 6, ...": how many of the config's numbers have which source.
    pub fn counts_text(&self, tr: &Translations) -> String {
        let one = |(source, count): &(Source, usize)| format!("{} {count}", tr.tr(&source.key()));
        self.counts.iter().map(one).collect::<Vec<_>>().join(", ")
    }

    /// What a report says of it, as rows of a table: the config's hash and the assumptions in short.
    fn rows(&self, tr: &Translations) -> Vec<(Vec<String>, bool)> {
        let t = |key: &str| tr.tr(key).to_string();
        let some = |list: Vec<String>| if list.is_empty() { t("provenance-none") } else { list.join(", ") };
        let mut rows = vec![vec![t("provenance-config"), self.config_sha256.clone()]];
        for (key, name, hash) in &self.files {
            let hash = hash.clone().unwrap_or_else(|why| t(&format!("provenance-{why}")));
            rows.push(vec![format!("{} {key}", t("provenance-file")), format!("{name}: {hash}")]);
        }
        rows.push(vec![t("provenance-counts"), self.counts_text(tr)]);
        let estimates = self.assumed.iter().map(|(path, value, _)| format!("{path} = {value}")).collect();
        rows.push(vec![t("provenance-assumed"), some(estimates)]);
        rows.push(vec![t("provenance-not-stated"), some(self.not_stated.clone())]);
        rows.push(vec![t("provenance-effects-off"), some(self.effects_off.clone())]);
        rows.into_iter().map(|cells| (cells, false)).collect()
    }
}

/// The section of a report that says what it was made with; `of` where it is of one machine's config.
pub fn blocks(of: Option<&Provenance>, tr: &Translations) -> Vec<Block> {
    let t = |key: &str| tr.tr(key).to_string();
    let mut rows = vec![
        (vec![t("provenance-program"), build_text(tr)], false),
        (vec![t("provenance-catalogue"), catalog_hash().to_string()], false),
    ];
    rows.extend(of.map(|p| p.rows(tr)).unwrap_or_default());
    vec![Block::Heading(t("provenance-title")), Block::Table(vec![t("report-item"), t("report-value")], rows)]
}

/// The same as a TOML table, for the file beside a result; `command` as it was given.
pub fn table(of: Option<&Provenance>, command: &[String]) -> Table {
    let (commit, modified) = commit();
    let text = |s: &str| Value::String(s.to_string());
    let list = |items: &[String]| Value::Array(items.iter().map(|s| text(s)).collect());
    let mut out = Table::new();
    out.insert("version".into(), text(VERSION));
    out.insert("commit".into(), text(commit));
    out.insert("modified".into(), Value::Boolean(modified));
    out.insert("date".into(), text(&crate::report::now()));
    out.insert("catalogue_sha256".into(), text(catalog_hash()));
    if !command.is_empty() {
        out.insert("command".into(), list(command));
    }
    let Some(p) = of else { return out };
    out.insert("machine".into(), text(&p.machine));
    out.insert("config_sha256".into(), text(&p.config_sha256));
    let counts = p.counts.iter().map(|(source, n)| (source.id().to_string(), Value::Integer(*n as i64)));
    out.insert("sources".into(), Value::Table(counts.collect()));
    out.insert("effects_off".into(), list(&p.effects_off));
    out.insert("not_stated".into(), list(&p.not_stated));
    let table = |rows: Vec<(String, Value)>| Value::Table(rows.into_iter().collect());
    let files = p.files.iter().map(|(key, name, hash)| {
        let hash = match hash {
            Ok(hash) => ("sha256".into(), text(hash)),
            Err(why) => ("not_hashed".into(), text(why)),
        };
        table(vec![("key".into(), text(key)), ("file".into(), text(name)), hash])
    });
    out.insert("file".into(), Value::Array(files.collect()));
    let assumed = p.assumed.iter().map(|(path, value, source)| {
        table(vec![("key".into(), text(path)), ("value".into(), text(value)), ("source".into(), text(source.id()))])
    });
    out.insert("assumed".into(), Value::Array(assumed.collect()));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Both components of a vector survive. A mixed origin stays an estimate,
    /// even if the first tag is from a catalogue. The interval ends are inclusive.
    #[test]
    fn inventory_preserves_individual_values_and_uncertainty() {
        let text = "[body]\nm = 2.0 # [catalogue] [estimate]\np = [1,3] # [chosen]\nx = 3.0 # [estimate]\n[bounds]\nbody.m=[1.0,2.0]\nbody.x=[1.0,2.0]\n";
        let cfg = text.parse().unwrap();
        let rows = inventory(text, &cfg, None);
        let at = |key| rows.iter().find(|r| r.path == key).unwrap();
        assert_eq!(rows.len(), 8);
        assert_eq!((at("body.m").source, at("body.m").coverage()), (Source::Estimate, "inside"));
        assert_eq!(at("body.x").coverage(), "outside");
        assert_eq!(at("body.p[0]").source, Source::Chosen);
        assert_eq!(at("body.p[1]").value.as_integer(), Some(3));
        assert_eq!(at("bounds.body.m[0]").coverage(), "bound");
    }

    /// FIPS 180-4's example "abc", given in two parts; and a hash of a config that only its values change: two layouts of
    /// one config, by hand "a.x = 1.0\na.y[0] = 2.0\nb = true\n".
    #[test]
    fn hashes_are_the_standards_and_of_the_values_alone() {
        let abc = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
        assert_eq!(sha256([b"a".as_slice(), b"bc"]), abc);
        let hash = |text: &str| config_hash(&Config::parse(text).unwrap());
        let one = hash("format_version = 1\nb = true\n[a]\nx = 1.0 # [estimate]\ny = [2.0]\n");
        assert_eq!(one, hash("format_version = 1\na = { y = [2.0], x = 1.0 }\nb = true\n"));
        assert_eq!(one, sha256([b"a.x = 1.0\na.y[0] = 2.0\nb = true\nformat_version = 1\n".as_slice()]));
        assert_ne!(one, hash("format_version = 1\nb = true\n[a]\nx = 1.0\ny = [2.1]\n"));
    }

    #[test]
    fn a_list_has_one_mark_for_all_of_it() {
        assert_eq!(marked_path("cycle.segment[12].target[0]"), "cycle.segment.target");
        assert_eq!(marked_path("motor.x.resistance_ohm"), "motor.x.resistance_ohm");
    }

    /// A file of exactly the largest size is hashed, one byte more is said to be too large; a folder is no file, and one
    /// that is not there cannot be read.
    #[test]
    fn only_a_file_of_a_sane_size_is_hashed() {
        let folder = std::env::temp_dir().join(format!("sim-provenance-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join("abc").display().to_string();
        std::fs::write(&file, "abc").unwrap();
        assert_eq!(file_hash(&file, 3), Ok(sha256([b"abc".as_slice()])));
        assert_eq!(file_hash(&file, 2), Err("too-large"));
        assert_eq!(file_hash(&folder.display().to_string(), 3), Err("not-a-file"));
        assert_eq!(file_hash(&format!("{file}d"), 3), Err("unreadable"));
        std::fs::remove_dir_all(folder).unwrap();
    }
}
